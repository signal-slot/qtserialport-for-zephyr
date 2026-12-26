// Copyright (C) 2026 The Qt Company Ltd.
// SPDX-License-Identifier: LicenseRef-Qt-Commercial OR LGPL-3.0-only OR GPL-2.0-only OR GPL-3.0-only

// QSerialPort on Zephyr's UART API, interrupt driven.
//
// This file includes Zephyr's headers, which exist only inside a Zephyr
// build, so Qt's own build does not compile it: the Zephyr build of the
// application does (qt-zephyr-port, CONFIG_QT_SERIALPORT), and links it
// with the static QtSerialPort library. It needs CONFIG_SERIAL,
// CONFIG_UART_INTERRUPT_DRIVEN and CONFIG_RING_BUFFER.
//
// A port is a UART device; its name is the device's name, as
// QSerialPortInfo::availablePorts() lists it ("uart0", "uart@40000000").
// One QSerialPort at a time may have a port open.
//
// The UART interrupt handler moves bytes between the hardware and two ring
// buffers, and nothing else: it must not touch Qt. It wakes the event
// dispatcher of the port's thread, and the port moves the bytes between the
// ring buffers and QIODevice's buffers there. When the read buffer of the
// port is full (QSerialPort::setReadBufferSize()), the handler turns the
// receive interrupt off rather than drop bytes, so that the UART's own
// flow control, if any, holds the sender back.

#include "qserialport_p.h"
#include "qserialportinfo.h"
#include "qserialportinfo_p.h"
#include "qserialport_zephyr_devices_p.h"

#include <QtCore/qabstracteventdispatcher.h>
#include <QtCore/qstringlist.h>
#include <QtCore/qthread.h>

#include <zephyr/drivers/uart.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/atomic.h>
#include <zephyr/sys/ring_buffer.h>

#include <cerrno>
#include <iterator>

QT_BEGIN_NAMESPACE

#ifdef CONFIG_QT_SERIALPORT_RX_BUFFER_SIZE
static constexpr uint32_t RxRingSize = CONFIG_QT_SERIALPORT_RX_BUFFER_SIZE;
#else
static constexpr uint32_t RxRingSize = 1024;
#endif
#ifdef CONFIG_QT_SERIALPORT_TX_BUFFER_SIZE
static constexpr uint32_t TxRingSize = CONFIG_QT_SERIALPORT_TX_BUFFER_SIZE;
#else
static constexpr uint32_t TxRingSize = 1024;
#endif
// Ports that can be open at the same time.
static constexpr int MaxOpenPorts = 8;

struct QSerialPortZephyrUart
{
    const struct device *dev = nullptr;

    // The ring buffers have one reader and one writer each, so they need no
    // lock, except where the interrupt handler and the port decide together
    // whether an interrupt is on: see rxStalled and the transmit interrupt.
    struct k_spinlock lock;
    struct ring_buf rx;
    struct ring_buf tx;
    uint8_t rxData[RxRingSize];
    uint8_t txData[TxRingSize];
    bool rxStalled = false; // the handler turned the receive interrupt off
    bool txEnabled = false;

    atomic_t txDone = ATOMIC_INIT(0); // bytes the hardware took since the last look
    atomic_t pending = ATOMIC_INIT(0); // the handler has done something
    struct k_sem event;                // given with pending, for waitFor...()
    struct k_work wake;
    atomic_ptr_t dispatcher = ATOMIC_PTR_INIT(nullptr); // QAbstractEventDispatcher *

    struct uart_config restored;
    bool hasRestored = false;
};

static struct k_spinlock s_openLock;
static const struct device *s_open[MaxOpenPorts];

static bool claimDevice(const struct device *dev)
{
    k_spinlock_key_t key = k_spin_lock(&s_openLock);
    const struct device **free = nullptr;
    bool taken = false;
    for (const struct device *&slot : s_open) {
        taken = taken || slot == dev;
        if (!slot && !free)
            free = &slot;
    }
    const bool claimed = !taken && free;
    if (claimed)
        *free = dev;
    k_spin_unlock(&s_openLock, key);
    return claimed;
}

static void releaseDevice(const struct device *dev)
{
    k_spinlock_key_t key = k_spin_lock(&s_openLock);
    for (const struct device *&slot : s_open) {
        if (slot == dev)
            slot = nullptr;
    }
    k_spin_unlock(&s_openLock, key);
}

static void wakeHandler(struct k_work *work)
{
    auto *uart = CONTAINER_OF(work, QSerialPortZephyrUart, wake);
    if (auto *dispatcher = static_cast<QAbstractEventDispatcher *>(atomic_ptr_get(&uart->dispatcher)))
        dispatcher->wakeUp();
}

// The UART interrupt handler (or, for an emulated UART, a work queue
// thread). Uses the ring buffers, atomics, k_sem_give and k_work_submit
// only, which all may be used there.
static void uartIsr(const struct device *dev, void *userData)
{
    auto *uart = static_cast<QSerialPortZephyrUart *>(userData);
    bool woke = false;

    uart_irq_update(dev);
    while (uart_irq_is_pending(dev) > 0) {
        bool progress = false;
        if (uart_irq_rx_ready(dev) > 0) {
            k_spinlock_key_t key = k_spin_lock(&uart->lock);
            uint8_t *data;
            const uint32_t room = ring_buf_put_claim(&uart->rx, &data, RxRingSize);
            if (room == 0) {
                uart_irq_rx_disable(dev);
                uart->rxStalled = true;
            } else {
                const int got = uart_fifo_read(dev, data, int(room));
                ring_buf_put_finish(&uart->rx, got > 0 ? uint32_t(got) : 0);
                progress = got > 0;
            }
            k_spin_unlock(&uart->lock, key);
            woke = true;
        }
        if (uart_irq_tx_ready(dev) > 0) {
            k_spinlock_key_t key = k_spin_lock(&uart->lock);
            uint8_t *data;
            const uint32_t size = ring_buf_get_claim(&uart->tx, &data, TxRingSize);
            if (size == 0) {
                uart_irq_tx_disable(dev);
                uart->txEnabled = false;
            } else {
                const int sent = uart_fifo_fill(dev, data, int(size));
                ring_buf_get_finish(&uart->tx, sent > 0 ? uint32_t(sent) : 0);
                if (sent > 0) {
                    atomic_add(&uart->txDone, sent);
                    progress = true;
                }
            }
            k_spin_unlock(&uart->lock, key);
            woke = true;
        }
        if (!progress)
            break;
        uart_irq_update(dev);
    }

    if (woke) {
        atomic_set(&uart->pending, 1);
        k_sem_give(&uart->event);
        k_work_submit(&uart->wake);
    }
}

static QSerialPortErrorInfo zephyrError(int error, QSerialPort::SerialPortError code,
                                        const char *what)
{
    return QSerialPortErrorInfo(code, QStringLiteral("%1: %2").arg(QLatin1StringView(what),
                                                                   qt_error_string(error)));
}

bool QSerialPortPrivate::open(QIODevice::OpenMode mode)
{
    Q_Q(QSerialPort);

    const QByteArray name = systemLocation.toUtf8();
    const struct device *dev = qzephyr_serialport_find(name.constData());
    if (!dev) {
        setError(QSerialPortErrorInfo(QSerialPort::DeviceNotFoundError,
                                      QSerialPort::tr("No UART device named %1").arg(systemLocation)));
        return false;
    }
    if (!claimDevice(dev)) {
        setError(QSerialPortErrorInfo(QSerialPort::PermissionError,
                                      QSerialPort::tr("The port is already open")));
        return false;
    }

    auto *u = new QSerialPortZephyrUart;
    u->dev = dev;
    ring_buf_init(&u->rx, RxRingSize, u->rxData);
    ring_buf_init(&u->tx, TxRingSize, u->txData);
    k_sem_init(&u->event, 0, 1);
    k_work_init(&u->wake, wakeHandler);
    u->hasRestored = uart_config_get(dev, &u->restored) == 0;
    uart = u;

    uart_irq_rx_disable(dev);
    uart_irq_tx_disable(dev);
    const int rc = uart_irq_callback_user_data_set(dev, uartIsr, u);
    if (rc != 0) {
        setError(zephyrError(-rc, QSerialPort::UnsupportedOperationError,
                             "The UART has no interrupt driven API"));
        uart = nullptr;
        delete u;
        releaseDevice(dev);
        return false;
    }

    if (!initialize(mode)) {
        uart_irq_callback_user_data_set(dev, nullptr, nullptr);
        if (u->hasRestored && settingsRestoredOnClose)
            uart_configure(dev, &u->restored);
        uart = nullptr;
        delete u;
        releaseDevice(dev);
        return false;
    }

    // Without an event dispatcher in the thread, only waitForReadyRead()
    // and waitForBytesWritten() move bytes.
    if (auto *dispatcher = QAbstractEventDispatcher::instance(q->thread())) {
        atomic_ptr_set(&u->dispatcher, dispatcher);
        awakeConnection = QObject::connect(dispatcher, &QAbstractEventDispatcher::awake, q, [this] {
            // awake() is emitted inside the dispatcher: the port's signals
            // are emitted from an event instead.
            if (uart && atomic_cas(&uart->pending, 1, 0)) {
                QMetaObject::invokeMethod(q_func(), [this] {
                    if (uart)
                        processUartEvents();
                }, Qt::QueuedConnection);
            }
        });
    }

    if (mode & QIODevice::ReadOnly)
        uart_irq_rx_enable(dev);
    return true;
}

bool QSerialPortPrivate::initialize(QIODevice::OpenMode mode)
{
    Q_UNUSED(mode);
    return configureUart();
}

void QSerialPortPrivate::close()
{
    QObject::disconnect(awakeConnection);
    awakeConnection = {};

    QSerialPortZephyrUart *u = uart;
    const struct device *dev = u->dev;

    // Let the bytes already given to the UART go out, as close() does on
    // other systems: as long as they take at the baud rate, plus a margin.
    const qint64 queued = ring_buf_size_get(&u->tx);
    const qint32 rate = qMax(outputBaudRate, 1);
    QDeadlineTimer deadline(queued * 10 * 1000 / rate + 100);
    while (!ring_buf_is_empty(&u->tx) && !deadline.hasExpired())
        k_sleep(K_MSEC(1));

    uart_irq_rx_disable(dev);
    uart_irq_tx_disable(dev);
    uart_irq_callback_user_data_set(dev, nullptr, nullptr);
    atomic_ptr_set(&u->dispatcher, nullptr);
    struct k_work_sync sync;
    k_work_cancel_sync(&u->wake, &sync);

    if (settingsRestoredOnClose && u->hasRestored)
        uart_configure(dev, &u->restored);

    uart = nullptr;
    delete u;
    releaseDevice(dev);
}

// Moves the received bytes into QIODevice's buffer; true if there were any.
bool QSerialPortPrivate::readNotification()
{
    Q_Q(QSerialPort);

    qint64 room = QSERIALPORT_BUFFERSIZE;
    if (readBufferMaxSize)
        room = qMin(room, readBufferMaxSize - buffer.size());

    qint64 newBytes = 0;
    while (room > 0) {
        uint8_t *data;
        const uint32_t size = ring_buf_get_claim(&uart->rx, &data, uint32_t(room));
        if (size == 0)
            break;
        buffer.append(reinterpret_cast<const char *>(data), size);
        ring_buf_get_finish(&uart->rx, size);
        newBytes += size;
        room -= size;
    }

    // The handler stopped receiving because the ring buffer was full.
    k_spinlock_key_t key = k_spin_lock(&uart->lock);
    if (uart->rxStalled && ring_buf_space_get(&uart->rx) > 0) {
        uart->rxStalled = false;
        uart_irq_rx_enable(uart->dev);
    }
    k_spin_unlock(&uart->lock, key);

    const int errors = uart_err_check(uart->dev);
    if (errors > 0) {
        QStringList what;
        if (errors & UART_ERROR_OVERRUN)
            what << QStringLiteral("overrun");
        if (errors & UART_ERROR_PARITY)
            what << QStringLiteral("parity");
        if (errors & UART_ERROR_FRAMING)
            what << QStringLiteral("framing");
        if (errors & UART_BREAK)
            what << QStringLiteral("break");
        if (errors & UART_ERROR_NOISE)
            what << QStringLiteral("noise");
        setError(QSerialPortErrorInfo(QSerialPort::ReadError,
                                      QSerialPort::tr("UART receive error: %1")
                                              .arg(what.join(QLatin1String(", ")))));
    }

    if (newBytes > 0 && !emittedReadyRead) {
        emittedReadyRead = true;
        emit q->readyRead();
        emittedReadyRead = false;
    }
    return newBytes > 0;
}

// Moves bytes of the write buffer to the transmit ring buffer.
bool QSerialPortPrivate::startAsyncWrite()
{
    bool moved = false;
    while (!writeBuffer.isEmpty()) {
        const qint64 size = writeBuffer.nextDataBlockSize();
        const uint32_t put = ring_buf_put(&uart->tx, reinterpret_cast<const uint8_t *>(writeBuffer.readPointer()),
                                          uint32_t(qMin<qint64>(size, TxRingSize)));
        if (put == 0)
            break;
        writeBuffer.free(put);
        moved = true;
    }
    if (moved) {
        // The handler turns the interrupt off when it finds the ring buffer
        // empty, under the lock: so it is on whenever bytes wait.
        k_spinlock_key_t key = k_spin_lock(&uart->lock);
        if (!uart->txEnabled) {
            uart->txEnabled = true;
            uart_irq_tx_enable(uart->dev);
        }
        k_spin_unlock(&uart->lock, key);
    }
    return true;
}

void QSerialPortPrivate::processUartEvents()
{
    Q_Q(QSerialPort);

    readNotification();
    if (!uart)
        return; // closed by a slot of readyRead()

    const qint64 written = atomic_clear(&uart->txDone);
    if (written > 0 && !emittedBytesWritten) {
        emittedBytesWritten = true;
        emit q->bytesWritten(written);
        emittedBytesWritten = false;
    }
    if (uart)
        startAsyncWrite();
}

// Waits until the interrupt handler has done something, then handles it.
bool QSerialPortPrivate::waitForUartEvents(QDeadlineTimer deadline)
{
    if (!atomic_cas(&uart->pending, 1, 0)) {
        const qint64 ms = deadline.remainingTime();
        if (k_sem_take(&uart->event, ms < 0 ? K_FOREVER : K_MSEC(ms)) != 0)
            return false;
        atomic_clear(&uart->pending);
    }
    return true;
}

bool QSerialPortPrivate::waitForReadyRead(int msecs)
{
    QDeadlineTimer deadline(msecs);
    for (;;) {
        startAsyncWrite();
        if (readNotification())
            return true;
        if (!uart)
            return false;
        const qint64 written = atomic_clear(&uart->txDone);
        if (written > 0 && !emittedBytesWritten) {
            emittedBytesWritten = true;
            emit q_func()->bytesWritten(written);
            emittedBytesWritten = false;
        }
        if (!uart)
            return false;
        if (!waitForUartEvents(deadline)) {
            setError(QSerialPortErrorInfo(QSerialPort::TimeoutError));
            return false;
        }
    }
}

bool QSerialPortPrivate::waitForBytesWritten(int msecs)
{
    if (writeBuffer.isEmpty() && ring_buf_is_empty(&uart->tx) && atomic_get(&uart->txDone) == 0)
        return false;

    QDeadlineTimer deadline(msecs);
    for (;;) {
        startAsyncWrite();
        const qint64 written = atomic_clear(&uart->txDone);
        if (written > 0) {
            if (!emittedBytesWritten) {
                emittedBytesWritten = true;
                emit q_func()->bytesWritten(written);
                emittedBytesWritten = false;
            }
            return true;
        }
        if (q_func()->isReadable())
            readNotification();
        if (!uart)
            return false;
        if (!waitForUartEvents(deadline)) {
            setError(QSerialPortErrorInfo(QSerialPort::TimeoutError));
            return false;
        }
    }
}

bool QSerialPortPrivate::startAsyncRead()
{
    // QSerialPort calls this when the application has read from the
    // buffer, which may make room for what waits in the ring buffer.
    if (uart && !ring_buf_is_empty(&uart->rx)) {
        atomic_set(&uart->pending, 1);
        if (auto *dispatcher = static_cast<QAbstractEventDispatcher *>(atomic_ptr_get(&uart->dispatcher)))
            dispatcher->wakeUp();
    }
    return true;
}

qint64 QSerialPortPrivate::writeData(const char *data, qint64 maxSize)
{
    qint64 toAppend = maxSize;
    if (writeBufferMaxSize && (writeBuffer.size() + toAppend > writeBufferMaxSize))
        toAppend = writeBufferMaxSize - writeBuffer.size();
    writeBuffer.append(data, toAppend);
    startAsyncWrite();
    return toAppend;
}

bool QSerialPortPrivate::flush()
{
    startAsyncWrite();
    return true;
}

bool QSerialPortPrivate::clear(QSerialPort::Directions directions)
{
    k_spinlock_key_t key = k_spin_lock(&uart->lock);
    if (directions & QSerialPort::Input) {
        ring_buf_reset(&uart->rx);
        if (uart->rxStalled) {
            uart->rxStalled = false;
            uart_irq_rx_enable(uart->dev);
        }
    }
    if (directions & QSerialPort::Output)
        ring_buf_reset(&uart->tx);
    k_spin_unlock(&uart->lock, key);
    return true;
}

// The UART's settings from the members, with one of them replaced by what
// a setter is asked for (the members change only when it succeeds).
struct UartSettings
{
    qint32 baudRate;
    QSerialPort::DataBits dataBits;
    QSerialPort::Parity parity;
    QSerialPort::StopBits stopBits;
    QSerialPort::FlowControl flowControl;
};

static bool toUartConfig(const UartSettings &s, struct uart_config *cfg, QString *why)
{
    cfg->baudrate = uint32_t(s.baudRate);
    switch (s.dataBits) {
    case QSerialPort::Data5: cfg->data_bits = UART_CFG_DATA_BITS_5; break;
    case QSerialPort::Data6: cfg->data_bits = UART_CFG_DATA_BITS_6; break;
    case QSerialPort::Data7: cfg->data_bits = UART_CFG_DATA_BITS_7; break;
    case QSerialPort::Data8: cfg->data_bits = UART_CFG_DATA_BITS_8; break;
    default: *why = QSerialPort::tr("Unknown number of data bits"); return false;
    }
    switch (s.parity) {
    case QSerialPort::NoParity: cfg->parity = UART_CFG_PARITY_NONE; break;
    case QSerialPort::EvenParity: cfg->parity = UART_CFG_PARITY_EVEN; break;
    case QSerialPort::OddParity: cfg->parity = UART_CFG_PARITY_ODD; break;
    case QSerialPort::SpaceParity: cfg->parity = UART_CFG_PARITY_SPACE; break;
    case QSerialPort::MarkParity: cfg->parity = UART_CFG_PARITY_MARK; break;
    default: *why = QSerialPort::tr("Unknown parity"); return false;
    }
    switch (s.stopBits) {
    case QSerialPort::OneStop: cfg->stop_bits = UART_CFG_STOP_BITS_1; break;
    case QSerialPort::OneAndHalfStop: cfg->stop_bits = UART_CFG_STOP_BITS_1_5; break;
    case QSerialPort::TwoStop: cfg->stop_bits = UART_CFG_STOP_BITS_2; break;
    default: *why = QSerialPort::tr("Unknown number of stop bits"); return false;
    }
    switch (s.flowControl) {
    case QSerialPort::NoFlowControl: cfg->flow_ctrl = UART_CFG_FLOW_CTRL_NONE; break;
    case QSerialPort::HardwareControl: cfg->flow_ctrl = UART_CFG_FLOW_CTRL_RTS_CTS; break;
    default:
        // XON/XOFF would have to be done in the interrupt handler.
        *why = QSerialPort::tr("Zephyr's UART API has no software flow control");
        return false;
    }
    return true;
}

static bool sameConfig(const struct uart_config &a, const struct uart_config &b)
{
    return a.baudrate == b.baudrate && a.parity == b.parity && a.stop_bits == b.stop_bits
            && a.data_bits == b.data_bits && a.flow_ctrl == b.flow_ctrl;
}

static bool applySettings(QSerialPortPrivate *d, const UartSettings &s)
{
    struct uart_config cfg;
    QString why;
    if (!toUartConfig(s, &cfg, &why)) {
        d->setError(QSerialPortErrorInfo(QSerialPort::UnsupportedOperationError, why));
        return false;
    }
    struct uart_config current;
    const bool known = uart_config_get(d->uart->dev, &current) == 0;
    if (known && sameConfig(current, cfg))
        return true;
    const int rc = uart_configure(d->uart->dev, &cfg);
    if (rc == 0)
        return true;
    // Without CONFIG_UART_USE_RUNTIME_CONFIGURE, or a driver that cannot
    // change this setting: only what the devicetree set works.
    d->setError(zephyrError(-rc, QSerialPort::UnsupportedOperationError,
                            "The UART refused the setting"));
    return false;
}

static UartSettings settingsOf(const QSerialPortPrivate *d)
{
    return { d->outputBaudRate, d->dataBits.value(), d->parity.value(), d->stopBits.value(),
             d->flowControl.value() };
}

bool QSerialPortPrivate::configureUart()
{
    if (inputBaudRate != outputBaudRate) {
        setError(QSerialPortErrorInfo(QSerialPort::UnsupportedOperationError,
                                      QSerialPort::tr("Zephyr's UART API has one baud rate for both directions")));
        return false;
    }
    return applySettings(this, settingsOf(this));
}

bool QSerialPortPrivate::setBaudRate()
{
    return configureUart();
}

bool QSerialPortPrivate::setBaudRate(qint32 baudRate, QSerialPort::Directions directions)
{
    if (directions != QSerialPort::AllDirections) {
        const qint32 other = (directions & QSerialPort::Input) ? outputBaudRate : inputBaudRate;
        if (other != baudRate) {
            setError(QSerialPortErrorInfo(QSerialPort::UnsupportedOperationError,
                                          QSerialPort::tr("Zephyr's UART API has one baud rate for both directions")));
            return false;
        }
    }
    UartSettings s = settingsOf(this);
    s.baudRate = baudRate;
    return applySettings(this, s);
}

bool QSerialPortPrivate::setDataBits(QSerialPort::DataBits dataBits)
{
    UartSettings s = settingsOf(this);
    s.dataBits = dataBits;
    return applySettings(this, s);
}

bool QSerialPortPrivate::setParity(QSerialPort::Parity parity)
{
    UartSettings s = settingsOf(this);
    s.parity = parity;
    return applySettings(this, s);
}

bool QSerialPortPrivate::setStopBits(QSerialPort::StopBits stopBits)
{
    UartSettings s = settingsOf(this);
    s.stopBits = stopBits;
    return applySettings(this, s);
}

bool QSerialPortPrivate::setFlowControl(QSerialPort::FlowControl flowControl)
{
    UartSettings s = settingsOf(this);
    s.flowControl = flowControl;
    return applySettings(this, s);
}

QSerialPort::PinoutSignals QSerialPortPrivate::pinoutSignals()
{
#ifdef CONFIG_UART_LINE_CTRL
    static const struct {
        uint32_t line;
        QSerialPort::PinoutSignal signal;
    } lines[] = {
        { UART_LINE_CTRL_DTR, QSerialPort::DataTerminalReadySignal },
        { UART_LINE_CTRL_RTS, QSerialPort::RequestToSendSignal },
        { UART_LINE_CTRL_DCD, QSerialPort::DataCarrierDetectSignal },
        { UART_LINE_CTRL_DSR, QSerialPort::DataSetReadySignal },
    };
    QSerialPort::PinoutSignals result;
    for (const auto &l : lines) {
        uint32_t value = 0;
        if (uart_line_ctrl_get(uart->dev, l.line, &value) == 0 && value)
            result |= l.signal;
    }
    return result;
#else
    return QSerialPort::NoSignal;
#endif
}

static bool setLine(QSerialPortPrivate *d, uint32_t line, bool set)
{
#ifdef CONFIG_UART_LINE_CTRL
    const int rc = uart_line_ctrl_set(d->uart->dev, line, set ? 1 : 0);
    if (rc == 0)
        return true;
    d->setError(zephyrError(-rc, QSerialPort::UnsupportedOperationError,
                            "The UART cannot set the line"));
#else
    Q_UNUSED(line);
    Q_UNUSED(set);
    d->setError(QSerialPortErrorInfo(QSerialPort::UnsupportedOperationError,
                                     QSerialPort::tr("CONFIG_UART_LINE_CTRL is off")));
#endif
    return false;
}

bool QSerialPortPrivate::setDataTerminalReady(bool set)
{
#ifdef CONFIG_UART_LINE_CTRL
    return setLine(this, UART_LINE_CTRL_DTR, set);
#else
    return setLine(this, 0, set);
#endif
}

bool QSerialPortPrivate::setRequestToSend(bool set)
{
#ifdef CONFIG_UART_LINE_CTRL
    return setLine(this, UART_LINE_CTRL_RTS, set);
#else
    return setLine(this, 0, set);
#endif
}

bool QSerialPortPrivate::sendBreak(int duration)
{
    Q_UNUSED(duration);
    setError(QSerialPortErrorInfo(QSerialPort::UnsupportedOperationError,
                                  QSerialPort::tr("Zephyr's UART API cannot send a break")));
    return false;
}

bool QSerialPortPrivate::setBreakEnabled(bool set)
{
    if (!set)
        return true;
    return sendBreak(0);
}

QSerialPortErrorInfo QSerialPortPrivate::getSystemError(int systemErrorCode) const
{
    if (systemErrorCode == -1)
        systemErrorCode = errno;
    QSerialPortErrorInfo error;
    error.errorString = qt_error_string(systemErrorCode);
    switch (systemErrorCode) {
    case ENODEV:
        error.errorCode = QSerialPort::DeviceNotFoundError;
        break;
    case EBUSY:
        error.errorCode = QSerialPort::PermissionError;
        break;
    case EIO:
        error.errorCode = QSerialPort::ResourceError;
        break;
    case ENOSYS:
    case ENOTSUP:
    case EINVAL:
        error.errorCode = QSerialPort::UnsupportedOperationError;
        break;
    default:
        error.errorCode = QSerialPort::UnknownError;
        break;
    }
    return error;
}

QList<qint32> QSerialPortPrivate::standardBaudRates()
{
    // What a UART can do depends on its clock; these are the usual ones.
    return { 1200, 2400, 4800, 9600, 19200, 38400, 57600, 115200, 230400, 460800, 921600,
             1000000, 2000000, 3000000 };
}

QList<QSerialPortInfo> QSerialPortInfo::availablePorts()
{
    const struct device *devices[16];
    const size_t count = qzephyr_serialport_devices(devices, std::size(devices));
    QList<QSerialPortInfo> ports;
    for (size_t i = 0; i < count; ++i) {
        QSerialPortInfoPrivate priv;
        priv.portName = QString::fromUtf8(devices[i]->name);
        priv.device = priv.portName;
        priv.description = QStringLiteral("Zephyr UART");
        ports.append(priv);
    }
    return ports;
}

QString QSerialPortInfoPrivate::portNameToSystemLocation(const QString &source)
{
    return source;
}

QString QSerialPortInfoPrivate::portNameFromSystemLocation(const QString &source)
{
    return source;
}

QT_END_NAMESPACE
