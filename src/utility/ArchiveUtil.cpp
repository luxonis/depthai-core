#include "ArchiveUtil.hpp"

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <optional>

#include "utility/ErrorMacros.hpp"
#include "utility/Logging.hpp"

namespace dai {
namespace utility {

void ArchiveUtil::init(NNArchiveEntry::Compression format) {
    auto* archivePtr = archive_read_new();
    DAI_CHECK_IN(archivePtr);
    aPtr = archivePtr;
    using F = NNArchiveEntry::Compression;
    switch(format) {
        case F::AUTO:
            archive_read_support_filter_all(aPtr);
            archive_read_support_format_all(aPtr);
            break;
        case F::TAR:
            archive_read_support_filter_none(aPtr);
            archive_read_support_format_tar(aPtr);
            break;
        case F::TAR_GZ:
            archive_read_support_filter_gzip(aPtr);
            archive_read_support_format_tar(aPtr);
            break;
        case F::TAR_XZ:
            archive_read_support_filter_xz(aPtr);
            archive_read_support_format_tar(aPtr);
            break;
        case F::RAW_FS:
        default:
            DAI_CHECK_IN(false);
            break;
    }
}

void ArchiveUtil::unpackArchiveInDirectory(const std::filesystem::path& directory) {
    struct archive* a = getA();
    struct archive_entry* entry = nullptr;
    std::filesystem::create_directories(directory);
    while(archive_read_next_header(a, &entry) == ARCHIVE_OK && entry != nullptr) {
        const auto entryPath = directory / archive_entry_pathname(entry);
        std::filesystem::remove(entryPath);
        if(archive_entry_filetype(entry) == AE_IFREG) {
            std::vector<uint8_t> data;
            readEntry(entry, data);
            std::ofstream out(entryPath, std::ios::binary);
            out.write(reinterpret_cast<const char*>(data.data()), data.size());
            out.close();
        } else {
            std::filesystem::create_directories(entryPath);
        }
        entry = nullptr;
    }
}

ArchiveUtil::ArchiveUtil(const std::vector<uint8_t>& data, NNArchiveEntry::Compression format) {
    init(format);
    const auto res = archive_read_open_memory(aPtr, data.data(), data.size());
    DAI_CHECK(res == ARCHIVE_OK, "Error when decompressing archive from memory.");
}

ArchiveUtil::ArchiveUtil(const std::filesystem::path& filepath, NNArchiveEntry::Compression format) {
    init(format);
#if defined(_WIN32) && defined(_MSC_VER)
    const auto res = archive_read_open_filename_w(aPtr, filepath.c_str(), 10240);
#else
    const auto res = archive_read_open_filename(aPtr, filepath.c_str(), 10240);
#endif
    DAI_CHECK_V(res == ARCHIVE_OK, "Error when decompressing {}.", filepath);
}

la_ssize_t ArchiveUtil::readCb(struct archive*, void* context, const void** buffer) {
    DAI_CHECK_IN(context);
    auto* cSelf = static_cast<ArchiveUtil*>(context);
    DAI_CHECK_IN(cSelf);
    return cSelf->archiveRead(buffer);
}

int ArchiveUtil::openCb(struct archive*, void* context) {
    DAI_CHECK_IN(context);
    auto* cSelf = static_cast<ArchiveUtil*>(context);
    DAI_CHECK_IN(cSelf);
    return cSelf->archiveOpen();
}

int ArchiveUtil::closeCb(struct archive*, void* context) {
    DAI_CHECK_IN(context);
    auto* cSelf = static_cast<ArchiveUtil*>(context);
    DAI_CHECK_IN(cSelf);
    return cSelf->archiveClose();
}

int ArchiveUtil::archiveOpen() {
    DAI_CHECK_IN(userOpenCallback);
    return (*userOpenCallback)();
}

int ArchiveUtil::archiveClose() {
    DAI_CHECK_IN(userCloseCallback);
    return (*userCloseCallback)();
}

int64_t ArchiveUtil::seekCb(struct archive*, void* context, int64_t offset, int whence) {
    DAI_CHECK_IN(context);
    auto* cSelf = static_cast<ArchiveUtil*>(context);
    DAI_CHECK_IN(cSelf);
    return cSelf->archiveSeek(offset, whence);
}

int64_t ArchiveUtil::archiveSeek(int64_t offset,  // NOLINT(bugprone-easily-swappable-parameters)
                                 int whence       // NOLINT(bugprone-easily-swappable-parameters)
) {
    DAI_CHECK_IN(userSeekCallback);
    std::optional<NNArchiveEntry::Seek> whenceConverted;
    switch(whence) {
        case SEEK_SET:
            whenceConverted = NNArchiveEntry::Seek::SET;
            break;
        case SEEK_CUR:
            whenceConverted = NNArchiveEntry::Seek::CUR;
            break;
        case SEEK_END:
            whenceConverted = NNArchiveEntry::Seek::END;
            break;
        default:
            DAI_CHECK_IN(false);
            break;
    }
    return (*userSeekCallback)(offset, *whenceConverted);
}

int64_t ArchiveUtil::skipCb(struct archive*, void* context, int64_t request) {
    DAI_CHECK_IN(context);
    auto* cSelf = static_cast<ArchiveUtil*>(context);
    DAI_CHECK_IN(cSelf);
    return cSelf->archiveSkip(request);
}

int64_t ArchiveUtil::archiveSkip(int64_t request) {
    DAI_CHECK_IN(userSkipCallback);
    return (*userSkipCallback)(request);
}

ArchiveUtil::ArchiveUtil(const std::function<int()>& openCallback,
                         const std::function<std::shared_ptr<std::vector<uint8_t>>()>& readCallback,
                         const std::function<int64_t(int64_t offset, NNArchiveEntry::Seek whence)>& seekCallback,
                         const std::function<int64_t(int64_t request)>& skipCallback,
                         const std::function<int()>& closeCallback,
                         NNArchiveEntry::Compression format)
    : userOpenCallback(openCallback),
      userReadCallback(readCallback),
      userSeekCallback(seekCallback),
      userSkipCallback(skipCallback),
      userCloseCallback(closeCallback) {
    init(format);
    auto res = archive_read_set_callback_data(aPtr, this);
    DAI_CHECK_IN(res == ARCHIVE_OK);
    res = archive_read_set_open_callback(aPtr, openCb);
    DAI_CHECK_IN(res == ARCHIVE_OK);
    res = archive_read_set_read_callback(aPtr, readCb);
    DAI_CHECK_IN(res == ARCHIVE_OK);
    res = archive_read_set_close_callback(aPtr, closeCb);
    DAI_CHECK_IN(res == ARCHIVE_OK);
    res = archive_read_set_seek_callback(aPtr, seekCb);
    DAI_CHECK_IN(res == ARCHIVE_OK);
    res = archive_read_set_skip_callback(aPtr, skipCb);
    DAI_CHECK_IN(res == ARCHIVE_OK);
    res = archive_read_open1(aPtr);
    DAI_CHECK(res == ARCHIVE_OK, "Couldn't open the archive. Did you provide the correct binary data to the read callback? Did your open callback return 0?");
}

ArchiveUtil::ArchiveUtil(struct archive* archivePtr) {
    DAI_CHECK_IN(archivePtr);
    aPtr = archivePtr;
}

struct archive* ArchiveUtil::getA() {
    DAI_CHECK_IN(aPtr);
    return aPtr;
}

int64_t ArchiveUtil::archiveRead(const void** buffer) {
    DAI_CHECK_IN(userReadCallback);
    userReadBuffer = (*userReadCallback)();
    DAI_CHECK(userReadBuffer, "Don't return nullptr from read callbacks.");
    *buffer = userReadBuffer->data();
    DAI_CHECK(userReadBuffer->size() <= static_cast<uint64_t>(std::numeric_limits<int64_t>::max()),
              "You can return at most int64_t MAX data->size() from read callbacks.");
    return static_cast<int64_t>(userReadBuffer->size());
}

void ArchiveUtil::readEntry(struct archive_entry* entry, std::vector<uint8_t>& out) {
    DAI_CHECK_IN(aPtr);
    out.clear();

    const auto readData = [this](uint8_t* buffer, size_t size) {
        const auto bytesRead = archive_read_data(aPtr, buffer, size);
        DAI_CHECK(bytesRead >= 0, fmt::format("Errors occurred when reading from archive using libarchive. Error - {}", bytesRead));
        return static_cast<size_t>(bytesRead);
    };

    const auto entrySize = archive_entry_size_is_set(entry) != 0 ? archive_entry_size(entry) : 0;
    if(entrySize > 0) {
        constexpr size_t MAX_ALLOCATION_FROM_ENTRY_HEADER = 256 * 1024 * 1024;
        const auto size = static_cast<size_t>(entrySize);
        size_t allocation = std::min(size, MAX_ALLOCATION_FROM_ENTRY_HEADER);
        size_t filled = 0;
        while(true) {
            out.reserve(allocation);
            out.resize(allocation);
            while(filled < out.size()) {
                const auto bytesRead = readData(out.data() + filled, out.size() - filled);
                if(bytesRead == 0) break;
                filled += bytesRead;
            }
            if(filled < out.size() || out.size() == size) break;
            allocation = out.size() > size - out.size() ? size : 2 * out.size();
        }
        out.resize(filled);
    }

    std::array<uint8_t, 16 * 1024> chunk{};
    while(true) {
        const auto bytesRead = readData(chunk.data(), chunk.size());
        if(bytesRead == 0) break;
        out.insert(out.end(), chunk.begin(), chunk.begin() + static_cast<std::ptrdiff_t>(bytesRead));
    }
}

bool ArchiveUtil::readEntry(const std::string& entryName, std::vector<uint8_t>& out) {
    struct archive_entry* entry = nullptr;
    while(archive_read_next_header(getA(), &entry) == ARCHIVE_OK) {
        std::string curEntryName(archive_entry_pathname(entry));
        if(curEntryName == entryName) {
            readEntry(entry, out);
            return true;
        }
    }
    return false;
}

ArchiveUtil::~ArchiveUtil() {
    if(aPtr != nullptr) {
        const auto res = archive_read_free(aPtr);
        if(res != ARCHIVE_OK) {
            logger::warn("Couldn't free archive memory using libarchive.");
        }
        aPtr = nullptr;
    }
}

bool ArchiveUtil::isJsonPath(const std::filesystem::path& path) {
    return path.extension() == ".json";
}

}  // namespace utility
}  // namespace dai
