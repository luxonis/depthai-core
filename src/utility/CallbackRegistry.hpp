#pragma once

#include <atomic>
#include <condition_variable>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <new>
#include <vector>

namespace dai {
namespace utility {

template <typename... Args>
class CallbackRegistry {
   public:
    using Callback = std::function<void(Args...)>;

    int add(Callback callback) {
        auto entry = std::make_shared<Entry>();
        entry->callback = std::move(callback);
        std::unique_lock<std::mutex> l(mtx);
        int id = nextId++;
        callbacks.emplace(id, std::move(entry));
        callbackCount = callbacks.size();
        return id;
    }

    bool remove(int id) {
        std::shared_ptr<Entry> entry;
        std::unique_lock<std::mutex> l(mtx);
        auto it = callbacks.find(id);
        if(it == callbacks.end()) return false;
        entry = it->second;
        callbacks.erase(it);
        callbackCount = callbacks.size();
        entry->removed = true;
        int callsOnThisThread = running == entry.get() ? 1 : 0;
        callEnded.wait(l, [&]() { return entry->calls == callsOnThisThread; });
        return true;
    }

    bool empty() const {
        return callbackCount == 0;
    }

    static bool callingOnThisThread() {
        return running != nullptr;
    }

    template <typename Invoke>
    void forEach(Invoke&& invoke) {
        if(empty()) return;
        std::vector<std::shared_ptr<Entry>> snapshot;
        {
            std::unique_lock<std::mutex> l(mtx);
            snapshot.reserve(callbacks.size());
            for(const auto& kv : callbacks) snapshot.push_back(kv.second);
        }
        for(const auto& entry : snapshot) {
            {
                std::unique_lock<std::mutex> l(mtx);
                if(entry->removed) continue;
                entry->calls++;
            }
            Call call(*this, entry.get());
            if(entry->callback) invoke(entry->callback);
        }
    }

    void resetInForkChild() {
        new(&mtx) std::mutex();
        new(&callEnded) std::condition_variable();
        for(auto& kv : callbacks) kv.second->calls = 0;
    }

   private:
    struct Entry {
        Callback callback;
        int calls = 0;
        bool removed = false;
    };

    class Call {
       public:
        Call(CallbackRegistry& registry, Entry* entry) : registry(registry), entry(entry), previous(running) {
            running = entry;
        }
        ~Call() {
            running = previous;
            {
                std::unique_lock<std::mutex> l(registry.mtx);
                entry->calls--;
            }
            registry.callEnded.notify_all();
        }
        Call(const Call&) = delete;
        Call& operator=(const Call&) = delete;

       private:
        CallbackRegistry& registry;
        Entry* entry;
        const Entry* previous;
    };

    static thread_local const Entry* running;

    std::mutex mtx;
    std::condition_variable callEnded;
    std::atomic<size_t> callbackCount{0};
    int nextId = 0;
    std::map<int, std::shared_ptr<Entry>> callbacks;
};

template <typename... Args>
thread_local const typename CallbackRegistry<Args...>::Entry* CallbackRegistry<Args...>::running = nullptr;

}  // namespace utility
}  // namespace dai
