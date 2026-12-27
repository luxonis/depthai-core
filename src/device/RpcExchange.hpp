#pragma once

#include <algorithm>
#include <nlohmann/json.hpp>
#include <utility>
#include <vector>

#include "nanorpc/core/client.h"
#include "nanorpc/packer/nlohmann_msgpack.h"

namespace dai {

class RpcExchange {
   public:
    using Buffer = nanorpc::core::type::buffer;

    template <typename Write, typename Read>
    Buffer call(Buffer request, const Write& write, const Read& read) {
        if(answerMissing) skipLateAnswers(write, read);
        answerMissing = true;
        write(std::move(request));
        auto answer = read();
        answerMissing = false;
        return answer;
    }

   private:
    template <typename Write, typename Read>
    void skipLateAnswers(const Write& write, const Read& read) {
        const int echo = ++lastEcho;
        const auto end = nlohmann::json::to_msgpack(echo);  // RVC2 answers the number and RVC4 [ok, error, number], so both packets end with it
        nanorpc::core::client<nanorpc::packer::nlohmann_msgpack> client([&](Buffer request) {
            write(std::move(request));
            auto answer = read();
            while(answer.size() < end.size() || !std::equal(end.rbegin(), end.rend(), answer.rbegin())) answer = read();
            return answer;
        });
        client.call("sum", std::vector<int>{echo});
    }

    bool answerMissing = false;  // The device answers in order, so the answer of a call that hit its read limit comes before the next one, or never
    int lastEcho = 1 << 30;
};

}  // namespace dai
