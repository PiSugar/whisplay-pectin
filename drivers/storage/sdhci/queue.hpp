#pragma once
#include <stdint.h>

// The requests a queueing card works on. Many reads and one write can be in
// the card. The rest wait here, reads and writes apart, so that a waiting
// write holds up no read.
//
// Port supplies the locks, the clock and the controller. Two locks matter:
// the queue's own, held for moments, and ownership of the card, which a
// thread needs to send commands itself. An owner may take the queue's lock,
// never the other way around.
namespace pectin::sdhci::queue {

constexpr unsigned slots = 32;
// Far beyond what a full queue of the largest requests takes.
constexpr uint64_t task_limit = 10000000;

struct Request {
    Request *next = nullptr;
    uint64_t lba = 0, blocks = 0;
    uint64_t done = 0;        // blocks that are finished
    uint32_t running = 0;     // blocks in the task that follows them
    uint64_t deadline = 0;
    bool write = false;
    bool waited = false;      // its thread sleeps in await(), so nobody else completes it
    bool finished = false, ok = false;
};

class List {
    Request *first = nullptr, *last = nullptr;
public:
    bool empty() const { return !first; }
    void push(Request &r) {
        r.next = nullptr;
        (first ? last->next : first) = &r;
        last = &r;
    }
    void push_front(Request &r) {
        r.next = first;
        if (!first) last = &r;
        first = &r;
    }
    Request *pop() {
        auto *r = first;
        if (r) first = r->next;
        return r;
    }
};

template<class Port>
class Queue {
    Port &port;
    List reads, writes, finished;
    Request *running[slots]{};
    unsigned count = 0, readers = 0;   // the slot after the readers is the write's
    bool on = false, held = false, fault = false;
    bool busy = false, resting = false, shown = false;

    struct Lock {
        Port &port;
        explicit Lock(Port &p) : port(p) { port.lock(); }
        ~Lock() { port.unlock(); }
    };

    void turn(bool value) { __atomic_store_n(&on, value, __ATOMIC_RELAXED); }

    void finish(Request &r, bool ok) {
        r.ok = ok;
        r.finished = true;
        if (r.waited) return port.wake();
        finished.push(r);
        port.kick();
    }

    void launch(unsigned slot, Request &r) {
        const auto left = r.blocks - r.done;
        r.running = left > Port::task_blocks ? Port::task_blocks : uint32_t(left);
        r.deadline = port.now() + task_limit;
        running[slot] = &r;
        ++count;
        busy = true;
        port.start(slot, r);
    }

    void show() {
        if (shown != (count != 0)) port.active(shown = !shown);
    }

    void fill() {
        if (!on || held || fault) return show();
        if (!running[readers])
            if (auto *r = writes.pop()) launch(readers, *r);
        for (unsigned slot = 0; slot < readers && !reads.empty(); ++slot)
            if (!running[slot]) launch(slot, *reads.pop());
        show();
    }

    void collect() {
        if (!on) return;
        const auto event = port.take();   // done slots, and whether something failed
        for (unsigned slot = 0; slot <= readers; ++slot) {
            auto *r = running[slot];
            if (!r) continue;
            if (event.done >> slot & 1) {
                running[slot] = nullptr;
                --count;
                r->done += r->running;
                if (r->done == r->blocks) finish(*r, true);
                else (r->write ? writes : reads).push_front(*r);
            } else if (port.now() >= r->deadline) {
                fault = true;
            }
        }
        fault |= event.failed;
        fill();
        if (!count || fault) port.wake();
    }

    // Empties the queue. Nothing uses the requests' memory any more.
    void drain(List &rest) {
        (void)port.take();
        for (auto &r : running) {
            if (r) rest.push(*r);
            r = nullptr;
        }
        while (auto *r = writes.pop()) rest.push(*r);
        while (auto *r = reads.pop()) rest.push(*r);
        count = 0;
        show();
        fault = held = false;
    }

    bool step(bool completing) {
        Request *r = nullptr;
        bool broken;
        {
            Lock lock(port);
            collect();
            broken = on && fault;
            if (!broken && completing) r = finished.pop();
        }
        if (broken) {
            port.own();
            recover();
            port.disown();
        } else if (r) {
            port.complete(*r);
        }
        return broken || r;
    }

    // Never as the card's owner: the worker needs the card after an error. The
    // worker itself gets here when a completion sends the next request. It
    // then has to keep the queue going.
    template<class Ready>
    void wait(Ready ready) {
        while (!ready()) {
            if (!port.worker()) {
                port.sleep(port.now() + task_limit);
                continue;
            }
            port.unlock();
            if (!step(false)) port.nap(port.now() + task_limit / 10);
            port.lock();
        }
    }

public:
    explicit constexpr Queue(Port &p) : port(p) {}

    // The owner calls these. The controller's queue is on when open() starts.
    void open(unsigned tasks) {
        Lock lock(port);
        readers = tasks - 1;
        resting = true;
        turn(true);
    }

    bool queueing() const { return __atomic_load_n(&on, __ATOMIC_RELAXED); }

    // False when the card doesn't queue or isn't the one the request is for.
    // The caller then has to deal with the request itself.
    bool submit(Request &r) {
        Lock lock(port);
        if (!on || !port.admits(r)) return false;
        (r.write ? writes : reads).push(r);
        fill();
        if (resting) {
            resting = false;
            port.kick();
        }
        return true;
    }

    // For a request with `waited` set.
    void await(Request &r) {
        port.lock();
        wait([&] { return r.finished; });
        port.unlock();
    }

    // Something that one thread at a time may use while it waits for requests.
    void acquire(bool &taken) {
        port.lock();
        wait([&] { return !taken; });
        taken = true;
        port.unlock();
    }

    void release(bool &taken) {
        Lock lock(port);
        taken = false;
        port.wake();
    }

    // Wait for the running tasks and keep the others back, so that the owner
    // can send commands until resume(). False when the card doesn't queue, or
    // no longer.
    bool pause() {
        {
            Lock lock(port);
            if (!on) return false;
            held = true;
            const auto limit = port.now() + 2 * task_limit;
            while (count && !fault) {
                if (port.now() >= limit) {
                    fault = true;
                } else if (!port.worker()) {
                    // The worker may be waiting for the card itself.
                    port.sleep(port.now() + task_limit / 100);
                    collect();
                } else {
                    port.unlock();
                    port.nap(port.now() + task_limit / 10);
                    port.lock();
                    collect();
                }
            }
        }
        if (!failed() && port.halt()) return true;
        fail();
        recover();
        return false;
    }

    void resume() {
        port.run();
        Lock lock(port);
        held = false;
        fill();
    }

    bool failed() {
        Lock lock(port);
        return fault;
    }

    void fail() {
        Lock lock(port);
        fault = true;
    }

    // After an error: leave queue mode and do what is unfinished one by one.
    void recover() {
        {
            Lock lock(port);
            if (!on || !fault) return;
            turn(false);
        }
        const bool usable = port.stop();
        List rest;
        {
            Lock lock(port);
            drain(rest);
        }
        while (auto *r = rest.pop()) {
            const bool ok = usable && port.retry(*r);
            Lock lock(port);
            finish(*r, ok);
        }
    }

    // The card is going away. Every request that isn't finished fails.
    void close() {
        {
            Lock lock(port);
            if (!on) return;
            turn(false);
        }
        port.abandon();
        List rest;
        Lock lock(port);
        drain(rest);
        while (auto *r = rest.pop()) finish(*r, false);
    }

    // The worker thread. Returns once there is nothing left to do now.
    void serve() {
        while (step(true)) {}
    }

    // When the worker has to look again without being woken, or 0 for never.
    // A quiet queue is looked at once more before submit() has to wake the
    // worker, which a steady stream of single requests would pay for.
    uint64_t rest() {
        Lock lock(port);
        if (!on) return 0;
        uint64_t next = port.now() + task_limit;
        for (auto *r : running)
            if (r && r->deadline < next) next = r->deadline;
        if (count) return next;
        resting = !busy;
        busy = false;
        return resting ? 0 : next;
    }
};

} // namespace pectin::sdhci::queue
