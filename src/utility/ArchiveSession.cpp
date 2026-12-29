#include "utility/ArchiveSession.hpp"

#include <system_error>
#include <utility>

namespace dai {
namespace utility {
namespace {

constexpr int ARCHIVE_READ_BLOCK_SIZE = 10240;

}  // namespace

ArchiveSession::ArchiveSession(const std::filesystem::path& archivePath, std::string failurePrefix) : path(archivePath), prefix(std::move(failurePrefix)) {
    reader.reset(archive_read_new());
    if(!reader) fail("cannot be opened");
    archive_read_support_filter_all(reader.get());
    archive_read_support_format_all(reader.get());
#ifdef _WIN32
    const auto opened = archive_read_open_filename_w(reader.get(), path.c_str(), ARCHIVE_READ_BLOCK_SIZE);
#else
    const auto opened = archive_read_open_filename(reader.get(), path.c_str(), ARCHIVE_READ_BLOCK_SIZE);
#endif
    if(opened != ARCHIVE_OK) fail("cannot be opened");
}

void ArchiveSession::fail(const char* action) const {
    std::string message = prefix + " " + action + ": " + path.string();
    if(reader) {
        const char* reason = archive_error_string(reader.get());
        if(reason != nullptr && reason[0] != '\0') {
            message.append(": ");
            message.append(reason);
        }
    }
    throw std::runtime_error(message);
}

void ArchiveSession::ensureConsumedFitsFile() const {
    if(!reader) return;
    const auto consumed = archive_filter_bytes(reader.get(), -1);
    if(consumed < 0) return;
    std::error_code error;
    const auto fileBytes = std::filesystem::file_size(path, error);
    if(error) return;
    if(static_cast<std::uint64_t>(consumed) > fileBytes) fail("cannot be read");
}

void ArchiveSession::close() {
    if(!reader) return;
    struct archive* raw = reader.release();
    const int result = archive_read_free(raw);
    if(result != ARCHIVE_OK && result != ARCHIVE_EOF) throw std::runtime_error(prefix + " cannot be closed: " + path.string());
}

}  // namespace utility
}  // namespace dai
