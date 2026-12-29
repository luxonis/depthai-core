#include <depthai/pipeline/node/host/Display.hpp>

#include "../../../helpers/law_test.hpp"

namespace {

struct EachSecond : dai::node::CustomNode<EachSecond> {  // Answers each second group
    std::vector<std::thread::id> threads;
    std::vector<std::pair<int64_t, int64_t>> groups;
    std::shared_ptr<dai::Buffer> processGroup(std::shared_ptr<dai::MessageGroup> in) override {
        threads.push_back(std::this_thread::get_id());
        const auto n = in->get<dai::Buffer>("a")->getSequenceNum();
        groups.emplace_back(n, in->get<dai::Buffer>("b")->getSequenceNum());
        return n % 2 ? numbered(n) : nullptr;
    }
};

}  // namespace

TEST_CASE("a HostNode gets each synchronized group in order, on the main thread when the user asks for it, and sends what it returns") {
    const bool mainThread = GENERATE(false, true);
    HostPipeline p;
    const auto node = p.create<EachSecond>();
    node->sendProcessingToPipeline(mainThread);
    const auto a = node->inputs["a"].createInputQueue(16, true), b = node->inputs["b"].createInputQueue(16, true);
    const auto out = node->out.createOutputQueue(16, true);
    p.start();
    std::vector<std::pair<int64_t, int64_t>> sent;
    for(int i = 0; i < 10; ++i) {
        sent.emplace_back(i, i);
        for(const auto& queue : {a, b}) {
            const auto message = numbered(i);
            message->setTimestamp(std::chrono::steady_clock::time_point(std::chrono::seconds(i)));
            queue->send(message);
        }
    }
    std::vector<int64_t> got;
    CHECK(soon([&] {
        if(mainThread) p.processTasks();
        for(auto n : drain(*out)) got.push_back(n);
        return got.size() == 5;
    }));
    p.stop(), p.wait();
    CHECK(got == std::vector<int64_t>{1, 3, 5, 7, 9});
    CHECK(node->groups == sent);
    for(auto id : node->threads) CHECK((id == std::this_thread::get_id()) == mainThread);
}

TEST_CASE("the window name of a Display cannot change after the start") {
    HostPipeline p;
    const auto display = p.create<dai::node::Display>(std::string("window"));
    display->input.createInputQueue();
    p.start();
    CHECK_THROWS(display->setWindowName("late"));
    CHECK(display->getWindowName() == "window");
}
