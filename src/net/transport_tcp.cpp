#include <NetworkClient.h>

#include "net/transport.h"

namespace {

class TcpTransport final : public ITransport {
public:
    bool connect(const char* host, uint16_t port, uint32_t timeout_ms) override {
        client_.stop();
        if (client_.connect(host, port, static_cast<int32_t>(timeout_ms)) == 0) { return false; }
        client_.setNoDelay(true);  // small frames (PONG) must not wait for Nagle
        return true;
    }
    bool connected() override { return client_.connected() != 0; }
    bool writeAll(const uint8_t* data, size_t len) override {
        size_t off = 0U;
        while (off < len) {
            const size_t n = client_.write(&data[off], len - off);
            if (n == 0U) { return false; }
            off += n;
        }
        return true;
    }
    size_t readSome(uint8_t* buf, size_t max) override {
        const int avail = client_.available();
        if (avail <= 0) { return 0U; }
        const size_t want = (static_cast<size_t>(avail) < max) ? static_cast<size_t>(avail) : max;
        const int n = client_.read(buf, want);
        return (n > 0) ? static_cast<size_t>(n) : 0U;
    }
    void close() override { client_.stop(); }

private:
    NetworkClient client_;
};

}  // namespace

ITransport& tcpTransport() {
    static TcpTransport t;
    return t;
}
