#pragma once

#include <archive.h>
#include <archive_entry.h>

#include <array>
#include <cstdint>
#include <filesystem>
#include <memory>
#include <stdexcept>
#include <string>

namespace dai {
namespace utility {

// One libarchive read of a file. The session opens every filter and format, requires the
// header walk to end at ARCHIVE_EOF, and frees the reader. A walk that reports consuming
// more bytes than the file contains is an error. Callbacks must not skip or free.
// readCurrentEntry consumes the current entry; forEachEntry discards whatever remains.
// Bytes passed to a read callback are valid only until that callback returns.
class ArchiveSession {
   public:
    ArchiveSession(const std::filesystem::path& archivePath, std::string failurePrefix);
    ~ArchiveSession() = default;
    ArchiveSession(const ArchiveSession&) = delete;
    ArchiveSession& operator=(const ArchiveSession&) = delete;
    ArchiveSession(ArchiveSession&&) = delete;
    ArchiveSession& operator=(ArchiveSession&&) = delete;

    template <class Fn>
    void forEachEntry(Fn&& visit) {
        if(!reader) fail("cannot be read");
        struct archive_entry* entry = nullptr;
        int result = ARCHIVE_OK;
        while((result = archive_read_next_header(reader.get(), &entry)) == ARCHIVE_OK) {
            if(entry == nullptr) fail("cannot be read");
            visit(entry);
            if(archive_read_data_skip(reader.get()) < 0) fail("cannot be read");
        }
        if(result != ARCHIVE_EOF) fail("cannot be read");
        ensureConsumedFitsFile();
        close();
    }

    template <class Fn>
    std::uint64_t readCurrentEntry(Fn&& sink) {
        if(!reader) fail("cannot be read");
        std::array<char, 8192> buffer{};
        std::uint64_t total = 0;
        la_ssize_t bytes = 0;
        while((bytes = archive_read_data(reader.get(), buffer.data(), buffer.size())) > 0) {
            sink(buffer.data(), static_cast<std::size_t>(bytes));
            total += static_cast<std::uint64_t>(bytes);
        }
        if(bytes < 0) fail("cannot be read");
        return total;
    }

    [[noreturn]] void fail(const char* action) const;

   private:
    struct Free {
        void operator()(struct archive* archive) const noexcept {
            if(archive != nullptr) archive_read_free(archive);
        }
    };

    void ensureConsumedFitsFile() const;
    void close();

    std::unique_ptr<struct archive, Free> reader;
    std::filesystem::path path;
    std::string prefix;
};

}  // namespace utility
}  // namespace dai
