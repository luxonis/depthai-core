#include "depthai/utility/Compression.hpp"

#include <fmt/format.h>
#include <fmt/std.h>

#include <cassert>
#include <filesystem>
#include <fstream>
#include <memory>
#include <stdexcept>

#include "archive.h"
#include "archive_entry.h"
#include "utility/ArchiveSession.hpp"

namespace dai {
namespace utility {

static void archiveFilesImpl(const std::filesystem::path& archivePath,
                             const std::vector<std::filesystem::path>& filesOnDisk,
                             const std::vector<std::string>& filesInArchive,
                             bool gzip) {
    if(filesOnDisk.size() != filesInArchive.size()) {
        throw std::invalid_argument("filesOnDisk and filesInArchive must have the same size");
    }

    char buff[8192];
    std::ifstream fileStream;

    std::unique_ptr<struct archive, decltype(&archive_write_free)> a(archive_write_new(), archive_write_free);
    const auto checkArchive = [&](bool ok, const char* action) {
        if(!ok) {
            const char* reason = archive_error_string(a.get());
            throw std::runtime_error(fmt::format("Failed to {} {}: {}", action, archivePath, reason ? reason : "unknown error"));
        }
    };

    if(gzip) archive_write_add_filter_gzip(a.get());
    archive_write_set_format_pax_restricted(a.get());
#ifdef _WIN32
    checkArchive(archive_write_open_filename_w(a.get(), archivePath.c_str()) >= ARCHIVE_WARN, "open archive");
#else
    checkArchive(archive_write_open_filename(a.get(), archivePath.c_str()) >= ARCHIVE_WARN, "open archive");
#endif
    for(size_t i = 0; i < filesOnDisk.size(); i++) {
        const auto& file = filesOnDisk[i];
        const std::string& outFile = filesInArchive[i];
        std::unique_ptr<struct archive_entry, decltype(&archive_entry_free)> entry(archive_entry_new(), archive_entry_free);
        archive_entry_set_pathname(entry.get(), outFile.c_str());
        archive_entry_set_filetype(entry.get(), AE_IFREG);
        archive_entry_set_perm(entry.get(), 0644);

        auto entrysize = static_cast<la_int64_t>(std::filesystem::file_size(file));
        archive_entry_set_size(entry.get(), entrysize);

        checkArchive(archive_write_header(a.get(), entry.get()) >= ARCHIVE_WARN, "write archive header for");
        fileStream.open(file, std::ios::binary);
        while(fileStream.read(buff, sizeof(buff))) {
            checkArchive(archive_write_data(a.get(), buff, fileStream.gcount()) == fileStream.gcount(), "write archive data for");
        }
        if(fileStream.gcount() > 0) {
            checkArchive(archive_write_data(a.get(), buff, fileStream.gcount()) == fileStream.gcount(), "write archive data for");
        }
        fileStream.close();
    }
    checkArchive(archive_write_close(a.get()) >= ARCHIVE_WARN, "close archive");
}

void archiveFiles(const std::filesystem::path& archivePath,
                  const std::vector<std::filesystem::path>& filesOnDisk,
                  const std::vector<std::string>& filesInArchive) {
    archiveFilesImpl(archivePath, filesOnDisk, filesInArchive, false);
}

void archiveFilesCompressed(const std::filesystem::path& archivePath,
                            const std::vector<std::filesystem::path>& filesOnDisk,
                            const std::vector<std::string>& filesInArchive) {
    archiveFilesImpl(archivePath, filesOnDisk, filesInArchive, true);
}

std::vector<std::string> filenamesInArchive(const std::filesystem::path& archivePath) {
    ArchiveSession session(archivePath, "Archive");
    std::vector<std::string> result;
    session.forEachEntry([&](struct archive_entry* entry) {
        const char* name = archive_entry_pathname(entry);
        if(name == nullptr) session.fail("cannot be read");
        result.emplace_back(name);
    });
    return result;
}

std::vector<uint8_t> readFileInArchive(const std::filesystem::path& archivePath, const std::string& fileInArchive) {
    ArchiveSession session(archivePath, "Archive");
    std::vector<uint8_t> result;
    bool found = false;
    session.forEachEntry([&](struct archive_entry* entry) {
        if(found) return;
        const char* name = archive_entry_pathname(entry);
        if(name == nullptr || fileInArchive != name) return;
        found = true;
        session.readCurrentEntry([&](const char* data, std::size_t size) { result.insert(result.end(), data, data + size); });
    });
    if(!found) throw std::runtime_error(fmt::format("File {} not found in archive {}.", fileInArchive, archivePath));
    return result;
}

void extractFiles(const std::filesystem::path& archivePath,
                  const std::vector<std::string>& filesInArchive,
                  const std::vector<std::filesystem::path>& filesOnDisk) {
    if(filesInArchive.size() != filesOnDisk.size()) {
        throw std::invalid_argument("filesInArchive and filesOnDisk must have the same size");
    }

    ArchiveSession session(archivePath, "Archive");
    session.forEachEntry([&](struct archive_entry* entry) {
        const char* name = archive_entry_pathname(entry);
        if(name == nullptr) return;
        for(size_t i = 0; i < filesInArchive.size(); i++) {
            if(filesInArchive[i] != name) continue;
            const auto& outFile = filesOnDisk[i];
            std::ofstream outFileStream(outFile, std::ios::binary);
            if(!outFileStream) throw std::runtime_error(fmt::format("Could not open file {} for writing.", outFile));
            session.readCurrentEntry([&](const char* data, std::size_t size) {
                outFileStream.write(data, static_cast<std::streamsize>(size));
                if(!outFileStream) throw std::runtime_error(fmt::format("Could not write file {}.", outFile));
            });
            break;
        }
    });
}

}  // namespace utility
}  // namespace dai
