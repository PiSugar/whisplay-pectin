#pragma once
#include <stdint.h>

namespace pectin::gt911 {
constexpr unsigned maxContacts = 5;
struct Point { uint8_t id; uint16_t x, y; };
// Normalize the physical panel axes once. A counterclockwise mount puts
// the panel's top edge at the left edge of the landscape desktop.
struct Location { int32_t x, y; };
constexpr Location location(Point p, uint32_t rotation) {
    const int32_t x=(int32_t(p.x)<<16)/479;
    const int32_t y=(int32_t(p.y)<<16)/639;
    return rotation==90 ? Location{y,65536-x} : Location{x,y};
}
struct Frame {
    Point points[maxContacts];
    unsigned count;
    bool contains(unsigned id) const {
        for (unsigned i=0; i<count; ++i)
            if (points[i].id==id) return true;
        return false;
    }
    bool decode(const uint8_t *bytes, unsigned n) {
        count=0;
        if (n>maxContacts) return false;
        for (unsigned i=0; i<n; ++i,bytes+=8) {
            const unsigned id=bytes[0]&15u;
            const unsigned x=bytes[1] | (unsigned(bytes[2])<<8);
            const unsigned y=bytes[3] | (unsigned(bytes[4])<<8);
            if (x>=480 || y>=640 || contains(id)) { count=0; return false; }
            // The Whisplay Plus sensor is mounted opposite the panel axes.
            points[count++]={uint8_t(id),uint16_t(479-x),uint16_t(639-y)};
        }
        return true;
    }
};

enum class Result { idle, ready, invalid, ioError };
template<class Transfer>
Result read(Transfer transfer, Frame &frame) {
    uint8_t status=0;
    const uint8_t query[]={0x81,0x4e}, points[]={0x81,0x4f}, ack[]={0x81,0x4e,0};
    if (!transfer(query,2,&status,1)) return Result::ioError;
    if (!(status&0x80)) return Result::idle;
    unsigned n=status&15;
    uint8_t data[maxContacts*8]{};
    Result result=Result::invalid;
    if (n<=maxContacts) {
        if (n && !transfer(points,2,data,n*8)) result=Result::ioError;
        else if (frame.decode(data,n)) result=Result::ready;
    }
    // Clear even a malformed ready report so INT can signal the next frame.
    if (!transfer(ack,3,nullptr,0)) return Result::ioError;
    return result;
}

// INT can precede the ready bit. Only retry idle status on the private
// work loop, never a failed transaction or an acknowledged packet.
template<class Transfer, class Clock, class Sleep>
Result readPending(Transfer transfer, Frame &frame, Clock now, Sleep sleep) {
    const auto began=now();
    for (;;) {
        const auto result=read(transfer,frame);
        if (result!=Result::idle || now()-began>=20000) return result;
        sleep(1);
    }
}

// macOS maps this digitizer to one absolute pointer. Track the first
// contact by ID even if subsequent packets reorder the fingers.
struct Pointer {
    Point point{};
    bool held=false, waiting=false;

    // Consume the entire waking gesture, even if scanout resumes before
    // lift-off. An existing drag still needs its normal button-up event.
    bool beginWake(const Frame &frame, bool woke) {
        if (!woke || !frame.count || held || waiting) return false;
        waiting=true;
        return true;
    }

    template<class Emit>
    void update(const Frame &frame, Emit emit) {
        if (held && !frame.contains(point.id)) {
            // IOHIDEventService only forwards buttons while in range.
            emit(point,true,false);
            emit(point,false,false);
            held=false;
            waiting=true;
        }
        if (!frame.count) {
            waiting=false;
            return;
        }
        if (waiting) return;
        for (unsigned i=0;i<frame.count;++i) {
            if (held && frame.points[i].id!=point.id) continue;
            point=frame.points[i];
            held=true;
            emit(point,true,true);
            break;
        }
    }
};
} // namespace pectin::gt911
