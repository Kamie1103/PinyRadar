#pragma once

#include <cstdint>
#include <cstring>

namespace COMM {

template <typename PacketT> class PacketStreamAssembler {
public:
    using Data = typename PacketT::Data_u;

    bool push(uint8_t _byte, Data &_frame)
    {
        lastRejected_ = false;
        if (offset_ == 0U && _byte != PacketT::ID) {
            return false;
        }

        buffer_.bytes[offset_++] = _byte;
        if (offset_ < PacketT::LEN) {
            return false;
        }

        const bool valid = PacketT::validate(buffer_);
        if (valid) {
            std::memcpy(_frame.bytes, buffer_.bytes, PacketT::LEN);
        } else {
            lastRejected_ = true;
        }
        reset();
        return valid;
    }

    void reset() { offset_ = 0U; }
    bool lastRejected() const { return lastRejected_; }

private:
    Data buffer_{};
    uint16_t offset_ = 0U;
    bool lastRejected_ = false;
};

} // namespace COMM
