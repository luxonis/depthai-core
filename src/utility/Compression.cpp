#include "depthai/utility/Compression.hpp"

#include <fmt/format.h>
#include <fmt/std.h>

#include <cassert>
#include <filesystem>
#include <fstream>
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

    struct archive* a = nullptr;
    struct archive_entry* entry = nullptr;
    char buff[8192];
    std::ifstream fileStream;

    a = archive_write_new();
    if(gzip) archive_write_add_filter_gzip(a);  // add gzip filter if requested
    archive_write_set_format_pax_restricted(a);
#ifdef _WIN32
    archive_write_open_filename_w(a, archivePath.c_str());
#else
    archive_write_open_filename(a, archivePath.c_str());
#endif
    for(size_t i = 0; i < filesOnDisk.size(); i++) {
        const auto& file = filesOnDisk[i];
        const std::string& outFile = filesInArchive[i];
        entry = archive_entry_new();
        archive_entry_set_pathname(entry, outFile.c_str());
        archive_entry_set_filetype(entry, AE_IFREG);
        archive_entry_set_perm(entry, 0644);

        auto entrysize = static_cast<la_int64_t>(std::filesystem::file_size(file));
        archive_entry_set_size(entry, entrysize);

        archive_write_header(a, entry);
        fileStream.open(file, std::ios::binary);
        while(fileStream.read(buff, sizeof(buff))) {
            archive_write_data(a, buff, fileStream.gcount());
        }
        if(fileStream.gcount() > 0) {
            archive_write_data(a, buff, fileStream.gcount());
        }
        fileStream.close();
        archive_entry_free(entry);
    }
    archive_write_close(a);
    archive_write_free(a);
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
