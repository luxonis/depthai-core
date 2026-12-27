#include "depthai/xlink/XLinkStream.hpp"

#include "XLink/XLink.h"
#include "depthai/utility/SharedMemory.hpp"
#include "depthai/xlink/XLinkConnection.hpp"
#include "spdlog/fmt/fmt.h"

namespace dai {

constexpr std::chrono::milliseconds XLinkStream::WAIT_FOR_STREAM_RETRY;
constexpr int XLinkStream::STREAM_OPEN_RETRIES;

XLinkStream::XLinkStream(const std::shared_ptr<XLinkConnection>& conn, const std::string& name, std::size_t maxWriteSize) : connection(conn), streamName(name) {
    if(name.empty()) throw std::invalid_argument("Cannot create XLinkStream using empty stream name");
    if(!connection || connection->getLinkId() == -1) throw std::invalid_argument("Cannot create XLinkStream using unconnected XLinkConnection");

    streamId = INVALID_STREAM_ID;

    for(int retryCount = 0; retryCount < STREAM_OPEN_RETRIES; retryCount++) {
        streamId = XLinkOpenStream(connection->getLinkId(), streamName.c_str(), static_cast<int>(maxWriteSize));
        if(streamId == INVALID_STREAM_ID) {
            std::this_thread::sleep_for(WAIT_FOR_STREAM_RETRY);
        } else {
            break;
        }
    }

    if(streamId == INVALID_STREAM_ID) throw std::runtime_error("Couldn't open stream");
}

XLinkStream::XLinkStream(XLinkStream&& other)
    : connection(std::move(other.connection)), streamName(std::exchange(other.streamName, {})), streamId(std::exchange(other.streamId, INVALID_STREAM_ID)) {}

XLinkStream& XLinkStream::operator=(XLinkStream&& other) {
    if(this != &other) {
        if(streamId != INVALID_STREAM_ID && (streamId != other.streamId || connection != other.connection)) {
            XLinkCloseStream(streamId);
        }
        connection = std::move(other.connection);
        streamId = std::exchange(other.streamId, INVALID_STREAM_ID);
        streamName = std::exchange(other.streamName, {});
    }
    return *this;
}

XLinkStream::~XLinkStream() {
    if(streamId != INVALID_STREAM_ID) {
        XLinkCloseStream(streamId);
    }
}

StreamPacketDesc::StreamPacketDesc(StreamPacketDesc&& other) noexcept
    : streamPacketDesc_t{other.data, other.length, other.fd, other.tRemoteSent, other.tReceived} {
    other.data = nullptr;
    other.length = 0;
    other.fd = -1;
    other.tRemoteSent = {};
    other.tReceived = {};
}

StreamPacketDesc& StreamPacketDesc::operator=(StreamPacketDesc&& other) noexcept {
    if(this != &other) {
        XLinkDeallocateMoveData(data, length);
        data = std::exchange(other.data, nullptr);
        length = std::exchange(other.length, 0);
        fd = std::exchange(other.fd, -1);
        tRemoteSent = std::exchange(other.tRemoteSent, {});
        tReceived = std::exchange(other.tReceived, {});
    }
    return *this;
}

StreamPacketDesc::~StreamPacketDesc() noexcept {
    XLinkDeallocateMoveData(data, length);
}

span<std::uint8_t> StreamPacketMemory::getData() {
    return {data, size};
}

span<const std::uint8_t> StreamPacketMemory::getData() const {
    return {data, size};
}

std::size_t StreamPacketMemory::getMaxSize() const {
    return length;
}

std::size_t StreamPacketMemory::getOffset() const {
    return 0;
}

void StreamPacketMemory::setSize(size_t size) {
    if(size > getMaxSize()) {
        throw std::invalid_argument("Cannot set size larger than max size");
    }
    this->size = size;
}

void XLinkStream::write(span<const uint8_t> data, span<const uint8_t> data2) const {
    auto status = XLinkWriteData2(streamId, data.data(), static_cast<int>(data.size()), data2.data(), data2.size());
    if(status != X_LINK_SUCCESS) {
        throw XLinkWriteError(status, streamName);
    }
}

void XLinkStream::write(span<const uint8_t> data) const {
    auto status = XLinkWriteData(streamId, data.data(), static_cast<int>(data.size()));
    if(status != X_LINK_SUCCESS) {
        throw XLinkWriteError(status, streamName);
    }
}
void XLinkStream::write(const void* data, std::size_t size) const {
    write(span<const uint8_t>(reinterpret_cast<const uint8_t*>(data), size));
}

void XLinkStream::write(long fd) const {
    auto status = XLinkWriteFd(streamId, fd);

    if(status != X_LINK_SUCCESS) {
        throw XLinkWriteError(status, streamName);
    }
}

void XLinkStream::write(long fd, span<const uint8_t> data) const {
    auto status = XLinkWriteFdData(streamId, fd, data.data(), data.size());

    if(status != X_LINK_SUCCESS) {
        throw XLinkWriteError(status, streamName);
    }
}

void XLinkStream::read(std::vector<std::uint8_t>& data) const {
    XLinkTimespec timestampReceived;
    read(data, timestampReceived);
}

void XLinkStream::read(std::vector<std::uint8_t>& data, XLinkTimespec& timestampReceived) const {
    long fd;
    read(data, fd, timestampReceived);

    if(fd >= 0) {
        try {
            SharedMemory mem(fd);
            const std::size_t expectedLength = mem.getSize();
            if(expectedLength > 0) {
                const auto memorySpan = mem.getData();
                const auto* memoryData = memorySpan.data();
                const std::size_t memoryLength = memorySpan.size();
                if(memoryData == nullptr || memoryLength < expectedLength) {
                    throw XLinkReadError(X_LINK_ERROR, streamName);
                }
                data.insert(data.end(), memoryData, memoryData + memoryLength);
            }
        } catch(const XLinkReadError&) {
            throw;
        } catch(const std::runtime_error&) {
            throw XLinkReadError(X_LINK_ERROR, streamName);
        }
    }
}

void XLinkStream::read(std::vector<std::uint8_t>& data, long& fd) const {
    XLinkTimespec timestampReceived;
    read(data, fd, timestampReceived);
}

void XLinkStream::read(std::vector<std::uint8_t>& data, long& fd, XLinkTimespec& timestampReceived) const {
    StreamPacketDesc packet;
    const auto status = XLinkReadMoveData(streamId, &packet);
    if(status != X_LINK_SUCCESS) {
        throw XLinkReadError(status, streamName);
    }
    data = std::vector<std::uint8_t>(packet.data, packet.data + packet.length);
    fd = packet.fd;
    timestampReceived = packet.tReceived;
}

std::vector<std::uint8_t> XLinkStream::read() const {
    std::vector<std::uint8_t> data;
    read(data);
    return data;
}

std::vector<std::uint8_t> XLinkStream::read(XLinkTimespec& timestampReceived) const {
    std::vector<std::uint8_t> data;
    read(data, timestampReceived);
    return data;
}

StreamPacketDesc XLinkStream::readMove() const {
    StreamPacketDesc packet;
    const auto status = XLinkReadMoveData(streamId, &packet);
    if(status != X_LINK_SUCCESS) {
        throw XLinkReadError(status, streamName);
    }
    return packet;
}

void XLinkStream::writeSplit(const void* d, std::size_t size, std::size_t split) const {
    const uint8_t* data = (const uint8_t*)d;
    std::size_t currentOffset = 0;
    std::size_t remaining = size;
    std::size_t sizeToTransmit = 0;
    XLinkError_t ret = X_LINK_SUCCESS;
    while(remaining > 0) {
        sizeToTransmit = remaining > split ? split : remaining;
        ret = XLinkWriteData(streamId, data + currentOffset, static_cast<int>(sizeToTransmit));
        if(ret != X_LINK_SUCCESS) {
            throw XLinkWriteError(ret, streamName);
        }
        currentOffset += sizeToTransmit;
        remaining = size - currentOffset;
    }
}

bool XLinkStream::write(const std::uint8_t* data, std::size_t size, std::chrono::milliseconds timeout) const {
    auto status = XLinkWriteDataWithTimeout(streamId, data, static_cast<int>(size), static_cast<unsigned int>(timeout.count()));
    if(status == X_LINK_SUCCESS) {
        return true;
    } else if(status == X_LINK_TIMEOUT) {
        return false;
    } else {
        throw XLinkWriteError(status, streamName);
    }
}

bool XLinkStream::write(const void* data, std::size_t size, std::chrono::milliseconds timeout) const {
    return write(reinterpret_cast<const std::uint8_t*>(data), size, timeout);
}

bool XLinkStream::write(const std::vector<std::uint8_t>& data, std::chrono::milliseconds timeout) const {
    return write(data.data(), data.size(), timeout);
}

std::vector<std::uint8_t> XLinkStream::read(std::chrono::milliseconds timeout) const {
    std::vector<std::uint8_t> data;
    if(!read(data, timeout)) {
        throw XLinkReadError(X_LINK_TIMEOUT, streamName);
    }
    return data;
}

bool XLinkStream::read(std::vector<std::uint8_t>& data, std::chrono::milliseconds timeout) const {
    StreamPacketDesc packet;
    const auto status = XLinkReadMoveDataWithTimeout(streamId, &packet, static_cast<unsigned int>(timeout.count()));
    if(status == X_LINK_SUCCESS) {
        data = std::vector<std::uint8_t>(packet.data, packet.data + packet.length);
        return true;
    } else if(status == X_LINK_TIMEOUT) {
        return false;
    } else {
        throw XLinkReadError(status, streamName);
    }
}

std::string XLinkStream::getStreamName() const {
    return streamName;
}

XLinkError::~XLinkError() = default;

XLinkReadError::XLinkReadError(XLinkError_t status, const std::string& streamName)
    : XLinkError(status, streamName, fmt::format("Couldn't read data from stream: '{}' ({})", streamName, XLinkConnection::convertErrorCodeToString(status))) {}

XLinkReadError::~XLinkReadError() = default;

XLinkWriteError::XLinkWriteError(XLinkError_t status, const std::string& streamName)
    : XLinkError(status, streamName, fmt::format("Couldn't write data to stream: '{}' ({})", streamName, XLinkConnection::convertErrorCodeToString(status))) {}

XLinkWriteError::~XLinkWriteError() = default;

}  // namespace dai
