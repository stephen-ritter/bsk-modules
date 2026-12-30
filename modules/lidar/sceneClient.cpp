#include "sceneClient.h"

#include <cstdint>
#include <cstring>
#include <stdexcept>
#include <zmq.h>

namespace {

// ---- protobuf, the little of it the scan messages use ----------------------------------
// Field numbers are those of scryer's crates/viz-wire/src/scan.rs.

void putVarint(std::string& out, uint64_t value)
{
    while (value >= 0x80) {
        out.push_back(static_cast<char>(value | 0x80));
        value >>= 7;
    }
    out.push_back(static_cast<char>(value));
}

void putBytes(std::string& out, uint32_t field, const char* data, size_t size)
{
    putVarint(out, (field << 3) | 2);
    putVarint(out, size);
    out.append(data, size);
}

void putDoubles(std::string& out, uint32_t field, const double* values, size_t count)
{
    static_assert(sizeof(double) == 8);
    putBytes(out, field, reinterpret_cast<const char*>(values), count * 8);
}

class Reader
{
public:
    Reader(const char* data, size_t size) : at(data), end(data + size) {}
    bool done() const { return at == end; }

    uint64_t varint()
    {
        uint64_t value = 0;
        for (int shift = 0; shift < 64; shift += 7) {
            if (at == end) {
                break;
            }
            const auto byte = static_cast<uint8_t>(*at++);
            value |= static_cast<uint64_t>(byte & 0x7F) << shift;
            if (!(byte & 0x80)) {
                return value;
            }
        }
        throw std::runtime_error("the renderer's scan reply is malformed");
    }

    Reader bytes()
    {
        const uint64_t size = varint();
        if (size > static_cast<uint64_t>(end - at)) {
            throw std::runtime_error("the renderer's scan reply is cut short");
        }
        Reader part(at, size);
        at += size;
        return part;
    }

    std::string text() const { return std::string(at, end); }

    template<typename T>
    std::vector<T> packed() const
    {
        std::vector<T> out(static_cast<size_t>(end - at) / sizeof(T));
        std::memcpy(out.data(), at, out.size() * sizeof(T));
        return out;
    }

private:
    const char* at;
    const char* end;
};

SceneScan readScan(const char* data, size_t size)
{
    SceneScan scan;
    std::string error;
    Reader reply(data, size);
    while (!reply.done()) {
        const uint64_t tag = reply.varint();
        if ((tag & 7) != 2) {
            throw std::runtime_error("the renderer's scan reply is malformed");
        }
        Reader part = reply.bytes();
        switch (tag >> 3) {
        case 1: scan.range = part.packed<double>(); break;
        case 2: scan.incidence = part.packed<float>(); break;
        case 3: scan.reflectance = part.packed<float>(); break;
        case 4:
            while (!part.done()) {
                const uint64_t zigzag = part.varint();
                scan.craft.push_back(static_cast<int>(zigzag >> 1) ^ -static_cast<int>(zigzag & 1));
            }
            break;
        case 5: scan.names.push_back(part.text()); break;
        case 6: error = part.text(); break;
        default: break;
        }
    }
    if (!error.empty()) {
        throw std::runtime_error("the renderer refused the scan: " + error);
    }
    return scan;
}

} // namespace

SceneClient::~SceneClient()
{
    this->close();
}

void SceneClient::close()
{
    if (this->socket) {
        zmq_close(this->socket);
        this->socket = nullptr;
    }
    if (this->context) {
        zmq_ctx_term(this->context);
        this->context = nullptr;
    }
}

void SceneClient::connect(const std::string& address, int timeoutMs)
{
    this->close();
    this->endpoint = address;
    this->context = zmq_ctx_new();
    this->socket = zmq_socket(this->context, ZMQ_REQ);
    const int linger = 0;
    zmq_setsockopt(this->socket, ZMQ_LINGER, &linger, sizeof linger);
    zmq_setsockopt(this->socket, ZMQ_RCVTIMEO, &timeoutMs, sizeof timeoutMs);
    zmq_setsockopt(this->socket, ZMQ_SNDTIMEO, &timeoutMs, sizeof timeoutMs);
    if (zmq_connect(this->socket, address.c_str()) != 0) {
        const std::string why = zmq_strerror(zmq_errno());
        this->close();
        throw std::runtime_error("cannot connect to a renderer at " + address + ": " + why);
    }
}

SceneScan SceneClient::scan(const std::string& carrier,
                            const std::vector<ScenePose>& poses,
                            const std::array<double, 3>& origin,
                            const std::vector<double>& directions,
                            double maxRange)
{
    std::string slice;
    for (const auto& pose : poses) {
        std::string part;
        putBytes(part, 1, pose.name.data(), pose.name.size());
        putDoubles(part, 2, pose.position.data(), 3);
        putDoubles(part, 3, pose.sigma.data(), 3);
        putBytes(slice, 1, part.data(), part.size());
    }
    putDoubles(slice, 2, origin.data(), 3);
    putDoubles(slice, 3, directions.data(), directions.size());
    std::string request;
    putBytes(request, 1, carrier.data(), carrier.size());
    putBytes(request, 2, slice.data(), slice.size());
    putVarint(request, (3 << 3) | 1);
    request.append(reinterpret_cast<const char*>(&maxRange), sizeof maxRange);

    if (zmq_send(this->socket, "SCAN", 4, ZMQ_SNDMORE) < 0 ||
        zmq_send(this->socket, request.data(), request.size(), 0) < 0) {
        throw std::runtime_error("no renderer at " + this->endpoint + " takes the scan");
    }
    std::vector<std::string> frames;
    int more = 1;
    while (more) {
        zmq_msg_t frame;
        zmq_msg_init(&frame);
        if (zmq_msg_recv(&frame, this->socket, 0) < 0) {
            zmq_msg_close(&frame);
            throw std::runtime_error("the renderer at " + this->endpoint +
                                     " did not answer the scan in time");
        }
        frames.emplace_back(static_cast<const char*>(zmq_msg_data(&frame)), zmq_msg_size(&frame));
        more = zmq_msg_more(&frame);
        zmq_msg_close(&frame);
    }
    if (frames.size() != 2 || frames[0] != "SCAN") {
        throw std::runtime_error("the renderer at " + this->endpoint +
                                 " does not know scans; it needs a scryer that does");
    }
    SceneScan scan = readScan(frames[1].data(), frames[1].size());
    const size_t rays = directions.size() / 3;
    if (scan.range.size() != rays || scan.incidence.size() != rays ||
        scan.reflectance.size() != rays || scan.craft.size() != rays) {
        throw std::runtime_error("the renderer answered for other rays than it was asked");
    }
    return scan;
}
