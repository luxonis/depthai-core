#pragma once

#include <cstdint>
#include <string>

#include "nanorpc/core/detail/pack_meta.h"
#include "nanorpc/core/type.h"
#include "nanorpc/packer/nlohmann_msgpack.h"
#include "nanorpc/version/core.h"

namespace dai {

class RpcExchange {
   public:
    using Buffer = nanorpc::core::type::buffer;

    template <typename Write, typename Read>
    bool sync(const Write& write, const Read& read) {
        if(!answerMissing) return false;
        const std::uint32_t token = nextToken();
        const Buffer expected = makeFenceResponse(token);
        write(makeFenceRequest(token));
        while(read() != expected) {
        }
        answerMissing = false;
        return true;
    }

    template <typename Write, typename Read>
    Buffer call(const Buffer& request, const Write& write, const Read& read) {
        sync(write, read);
        write(request);
        answerMissing = true;
        auto answer = read();
        answerMissing = false;
        return answer;
    }

   private:
    std::uint32_t nextToken() {
        ++lastToken;
        if(lastToken == nanorpc::version::core::protocol::value) ++lastToken;
        return lastToken;
    }

    static Buffer makeFenceRequest(std::uint32_t token) {
        return nanorpc::packer::nlohmann_msgpack{}.pack(token).to_buffer();
    }

    static Buffer makeFenceResponse(std::uint32_t token) {
        const std::string message = "[nanorpc::core::server::execute] Unsupported protocol version \"" + std::to_string(token) + "\".";
        return nanorpc::packer::nlohmann_msgpack{}
            .pack(nanorpc::version::core::protocol::value)
            .pack(nanorpc::core::detail::pack::meta::type::response)
            .pack(nanorpc::core::detail::pack::meta::status::fail)
            .pack(message)
            .to_buffer();
    }

    bool answerMissing = false;  // True after a request is written until its reply is read
    std::uint32_t lastToken = nanorpc::version::core::protocol::value;
};

}  // namespace dai
