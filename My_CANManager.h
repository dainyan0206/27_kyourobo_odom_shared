#ifndef CAN_MANAGER_H
#define CAN_MANAGER_H

#include "mbed.h"
#include <cstdio>
#include <cstddef>
#include <cstdint>

// 受信側が実装するインターフェース。
class CANReceiver {
public:
    virtual ~CANReceiver() = default;
    virtual bool handle_message(const CANMessage& msg) = 0;
};

// CAN IRQではEventQueueへの通知だけを行い、受信処理は専用スレッドで実行する。
// add_receiver() は start() より前に呼ぶこと。
class CANManager {
private:
    struct ReceiverHandler {
        void* instance;
        bool (*handler)(void* instance, const CANMessage& msg);
    };

    static constexpr size_t MAX_RECEIVERS = 8;
    ReceiverHandler _receivers[MAX_RECEIVERS];
    size_t _receiver_count;

    CAN& _can;
    EventQueue _queue;
    Thread _rx_thread;
    volatile bool _rx_event_queued;
    volatile uint32_t _queue_overflow_count;
    bool _started;

public:
    explicit CANManager(CAN& can, osPriority_t priority = osPriorityHigh)
        : _receivers{},
          _receiver_count(0),
          _can(can),
          _queue(32 * EVENTS_EVENT_SIZE),
          _rx_thread(priority, OS_STACK_SIZE),
          _rx_event_queued(false),
          _queue_overflow_count(0),
          _started(false) {}

    template <typename T>
    bool add_receiver(T* receiver) {
        if (_started || receiver == nullptr || _receiver_count >= MAX_RECEIVERS) {
            printf("[ERROR] CANManager: receiver registration failed\n");
            return false;
        }
        _receivers[_receiver_count].instance = static_cast<void*>(receiver);
        _receivers[_receiver_count].handler = [](void* obj, const CANMessage& msg) -> bool {
            return static_cast<T*>(obj)->handle_message(msg);
        };
        ++_receiver_count;
        return true;
    }

    void start() {
        if (_started) return;
        _started = true;
        _rx_thread.start(callback(&_queue, &EventQueue::dispatch_forever));
        _can.attach(callback(this, &CANManager::on_can_interrupt), CAN::RxIrq);
    }

    uint32_t queue_overflow_count() const {
        return core_util_atomic_load_u32(&_queue_overflow_count);
    }

private:
    void on_can_interrupt() {
        if (!core_util_atomic_exchange_bool(&_rx_event_queued, true)) {
            if (_queue.call(callback(this, &CANManager::process_can_message)) == 0) {
                core_util_atomic_exchange_bool(&_rx_event_queued, false);
                ++_queue_overflow_count;
            }
        }
    }

    void dispatch_message(const CANMessage& msg) {
        const ReceiverHandler* end = _receivers + _receiver_count;
        for (const ReceiverHandler* p = _receivers; p < end; ++p) {
            if (p->handler(p->instance, msg)) break;
        }
    }

    void process_can_message() {
        CANMessage msg;
        while (true) {
            while (_can.read(msg)) dispatch_message(msg);

            core_util_atomic_exchange_bool(&_rx_event_queued, false);
            if (!_can.read(msg)) break;

            // フラグ解除直後に受信した1フレームをここで処理し、再度排出する。
            core_util_atomic_exchange_bool(&_rx_event_queued, true);
            dispatch_message(msg);
        }
    }
};

#endif
