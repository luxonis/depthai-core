#include <google/protobuf/descriptor.pb.h>
#include <google/protobuf/dynamic_message.h>

#include <opencv2/imgcodecs.hpp>
#include <opencv2/videoio.hpp>

#include "../../../ReplayArchiveFixture.hpp"
#include "mcap/mcap.hpp"
#include "replay_law.hpp"

namespace {
using Level = dai::RecordConfig::CompressionLevel;
const std::vector<Level> levels = {Level::NONE, Level::FASTEST, Level::FAST, Level::DEFAULT, Level::SLOW, Level::SLOWEST};

Frames randomRecording(Rand& r, Type type, int w, int h, int n, int maxPad, int64_t sequence = 7) {
    Frames x;
    std::chrono::nanoseconds t(r.integer(1, 1 << 30));
    for(int i = 0; i < n; ++i) {
        const int pad = 2 * r.integer(0, maxPad);
        x.push_back(randomFrame(r, type, w, h, sequence, t, pad));
        sequence += r.integer(1, 4);
        t += std::chrono::nanoseconds(r.integer(0, 40'000'001));
    }
    return x;
}
fs::path archiveOf(const fs::path& folder, const fs::path& tar, const std::string& prefix) {
    std::vector<replaytest::Member> members;
    for(const auto& e : fs::directory_iterator(folder)) members.push_back({prefix + e.path().filename().string(), fileBytes(e.path()), false, ""});
    replaytest::writeArchive(tar, members);
    return tar;
}
cv::Mat bgrOf(const dai::ImgFrame& f) {
    const auto type = f.getType();
    const int w = static_cast<int>(f.getWidth()), h = static_cast<int>(f.getHeight());
    Bytes x = pixels(f);
    if(type == Type::BGR888i) return cv::Mat(h, w, CV_8UC3, x.data()).clone();
    cv::Mat bgr;
    if(type == Type::RGB888i) {
        cv::cvtColor(cv::Mat(h, w, CV_8UC3, x.data()), bgr, cv::COLOR_RGB2BGR);
    } else if(type == Type::BGR888p || type == Type::RGB888p) {
        std::vector<cv::Mat> planes;
        for(int c : {0, 1, 2}) planes.emplace_back(h, w, CV_8UC1, x.data() + static_cast<ptrdiff_t>(type == Type::BGR888p ? c : 2 - c) * w * h);
        cv::merge(planes, bgr);
    } else if(type == Type::NV12 || type == Type::NV21 || type == Type::YUV420p) {
        const auto code = type == Type::NV12 ? cv::COLOR_YUV2BGR_NV12 : type == Type::NV21 ? cv::COLOR_YUV2BGR_NV21 : cv::COLOR_YUV2BGR_I420;
        cv::cvtColor(cv::Mat(h * 3 / 2, w, CV_8UC1, x.data()), bgr, code);
    } else if(type == Type::YUV422i) {
        cv::cvtColor(cv::Mat(h, w, CV_8UC2, x.data()), bgr, cv::COLOR_YUV2BGR_YUYV);
    } else {
        cv::cvtColor(cv::Mat(h, w, CV_8UC1, x.data()), bgr, cv::COLOR_GRAY2BGR);
    }
    return bgr;
}
void checkLosslessVideo(Rand& r, Type type, int maxPad, int count, const std::string& file = "rec/cam.avi", float fps = 0) {
    TempDir dir;
    const int w = 2 * r.integer(4, 12), h = 2 * r.integer(3, 8);
    const auto sent = randomRecording(r, type, w, h, count, maxPad);
    record(dir.path, sent, [&](auto& node) {
        if(fps > 0) node.setRecordVideoFile(dir / file).setRecordMetadataFile(fs::path(dir / file).replace_extension(".mcap")).setStreamFps(fps);
    });
    const auto check = [&](const Frames& got, bool metadata) {
        REQUIRE(got.size() == sent.size());
        for(size_t i = 0; i < sent.size(); ++i) {
            CHECK(maxAbs(bgrOf(*sent[i]), bgrOf(*got[i])) == 0);
            if(metadata) CHECK(metadataDiff(*sent[i], *got[i]) == "");
        }
    };
    const auto bgr = [](auto& node) { node.setOutFrameType(Type::BGR888i); };
    check(replay(dir / file, bgr), true);
    REQUIRE(fs::remove(fs::path(dir / file).replace_extension(".mcap")));
    check(replay(dir / file, bgr), false);
    if(type != Type::BGR888i) return;
    const auto plain = replay(dir / file);
    checkWithoutMetadata(plain, sent.size(), static_cast<int>(sent[0]->getWidth()), static_cast<int>(sent[0]->getHeight()));
    CHECK(plain[0]->getType() == Type::YUV420p);
}
std::vector<std::shared_ptr<dai::EncodedFrame>> jpegs(Rand& r, int w, int h, int n) {
    std::vector<std::shared_ptr<dai::EncodedFrame>> x;
    for(int i = 0; i < n; ++i) {
        auto e = std::make_shared<dai::EncodedFrame>();
        Bytes data;
        cv::imencode(".jpg", randomImage(r, w, h), data);
        e->setData(data);
        e->setProfile(dai::EncodedFrame::Profile::JPEG).setSize(w, h).setInstanceNum(3).setQuality(90).setBitrate(7).setLossless(false);
        e->setFrameType(dai::EncodedFrame::FrameType::I);
        setCapture(r, *e, 5 + 3 * i, 1s + i * 33333333ns);
        e->cam = randomSettings(r);
        e->transformation = randomCamera(r, w, h);
        x.push_back(e);
    }
    return x;
}
std::shared_ptr<std::vector<std::shared_ptr<dai::Buffer>>> playMessages(const fs::path& mcap) {
    dai::Pipeline p(false);
    auto node = p.create<dai::node::ReplayMetadataOnly>();
    node->setReplayFile(mcap).setFps(1000).setLoop(false);
    const auto got = collect<dai::Buffer>(node->out);
    p.start();
    p.wait();
    return got;
}
}  // namespace

TEST_CASE("the replay of recorded raw frames gives the recorded frames, also from an archive, and ignores a metadata file with a warning") {
    const auto type = GENERATE(Type::NV12, Type::YUV420p, Type::GRAY8, Type::RAW8, Type::BGR888i, Type::RGB888i, Type::BGR888p, Type::RGB888p, Type::RAW16);
    TempDir dir;
    Rand r(static_cast<unsigned>(type) + 1);
    const int w = 2 * r.integer(9, 30), h = 2 * r.integer(5, 25), n = r.integer(2, 4);
    const int64_t first = std::vector<int64_t>{0, 7, 99999997}[static_cast<unsigned>(type) % 3];
    const auto sent = randomRecording(r, type, w, h, n, 9, first);
    record(dir.path, sent, [](auto& node) { node.setFormat(dai::RecordFormat::RAW_FRAMES); });
    const auto folder = dir / "rec/cam";
    const bool explicitMetadata = static_cast<unsigned>(type) % 2 != 0;
    writeMcap(explicitMetadata ? dir / "other.mcap" : folder / "cam.mcap", randomRecording(r, type, w, h, n, 0, first));
    std::mutex mutex;
    std::vector<std::string> warnings;
    const LogCallback callback([&](const dai::LogMessage& m) {
        std::lock_guard<std::mutex> lock(mutex);
        if(m.payload.find("ignored metadata file for a .dai stream") != std::string::npos) warnings.push_back(m.payload);
    });
    const auto kind = static_cast<unsigned>(type) % 4;
    const auto source = kind == 0   ? folder
                        : kind == 1 ? archiveOf(folder, dir / "a.tar", "./")
                        : kind == 2 ? archiveOf(folder, dir / "b.tar.gz", "outer/")
                                    : archiveOf(folder, dir / "c.tar.xz", "x/y/");
    const auto got = replay(source, [&](auto& node) {
        node.setLogLevel(dai::LogLevel::WARN);
        if(explicitMetadata) node.setMetadataFile(dir / "other.mcap");
    });
    CAPTURE(type, first, explicitMetadata);
    CHECK(soon([&] {
        std::lock_guard<std::mutex> lock(mutex);
        return warnings.size() == 1;
    }));
    REQUIRE(got.size() == sent.size());
    for(size_t i = 0; i < sent.size(); ++i) {
        CHECK(metadataDiff(*sent[i], *got[i]) == "");
        CHECK(got[i]->getType() == type);
        CHECK(pixels(*got[i]) == pixels(*sent[i]));
    }
}

TEST_CASE("the replay of a lossless video gives the recorded pictures and their metadata, and without the .mcap file the pictures") {
    const auto type = GENERATE(Type::BGR888i, Type::BGR888p, Type::GRAY8, Type::NV12, Type::YUV422i, Type::YUV400p, Type::YUV420p);
    CAPTURE(type);
    Rand r(static_cast<unsigned>(type) + 1);
    checkLosslessVideo(r, type, type == Type::YUV400p ? 0 : 9, r.integer(2, 3));
}
TEST_CASE("the replay of a .mkv video gives the recorded pictures and their metadata") {
    const auto row = GENERATE(std::make_pair(1, 7.5f), std::make_pair(6, 29.97f));
    CAPTURE(row.first, row.second);
    Rand r(1);
    checkLosslessVideo(r, Type::BGR888i, 0, row.first, "out/cam.mkv", row.second);
}

TEST_CASE("the replay of an H.264 video of a real encoder gives each picture in its order, with and without a .mcap file") {
    TempDir dir;
    Rand r(1);
    const auto messages = randomRecording(r, Type::GRAY8, 64, 48, 9, 0);
    cv::VideoWriter writer((dir / "cam.mp4").string(), cv::CAP_FFMPEG, cv::VideoWriter::fourcc('a', 'v', 'c', '1'), 30, cv::Size(64, 48));
    if(!writer.isOpened()) SKIP("OpenCV has no H.264 encoder here");
    for(int i = 0; i < 9; ++i) writer.write(cv::Mat(48, 64, CV_8UC3, cv::Scalar::all(40 + 20 * i)));
    writer.release();
    writeMcap(dir / "cam.mcap", messages);
    for(const bool metadata : {true, false}) {
        if(!metadata) REQUIRE(fs::remove(dir / "cam.mcap"));
        const auto got = replay(dir / "cam.mp4", [](auto& node) { node.setOutFrameType(Type::BGR888i); });
        REQUIRE(got.size() == 9);
        if(!metadata) checkWithoutMetadata(got, 9, 64, 48);
        for(size_t i = 0; i < 9; ++i) {
            CHECK(maxAbs(bgrOf(*got[i]), cv::Mat(48, 64, CV_8UC3, cv::Scalar::all(40 + 20 * static_cast<double>(i)))) < 10);
            if(metadata) CHECK(metadataDiff(*messages[i], *got[i]) == "");
        }
    }
}

TEST_CASE("the replay of recorded JPEG pictures gives the pictures") {
    TempDir dir;
    Rand r(1);
    const auto sent = jpegs(r, 48, 32, 5);
    const bool video = GENERATE(true, false);
    record(dir.path, sent, [&](auto& node) { node.setFormat(video ? dai::RecordFormat::VIDEO : dai::RecordFormat::RAW_FRAMES); });
    const auto source = dir / (video ? "rec/cam.mp4" : "rec/cam");
    const auto check = [&](const Frames& got, Type type) {
        REQUIRE(got.size() == sent.size());
        for(size_t i = 0; i < sent.size(); ++i) {
            CHECK(got[i]->getSequenceNum() == sent[i]->getSequenceNum());
            CHECK(got[i]->getTimestampDevice() == sent[i]->getTimestampDevice());
            CHECK(got[i]->getType() == type);
            if(video) CHECK(metadataDiff(sent[i]->getImgFrameMeta(), *got[i]) == "");
            if(type != Type::GRAY8) continue;
            const auto data = sent[i]->getData();
            const cv::Mat want = cv::imdecode(cv::Mat(1, static_cast<int>(data.size()), CV_8UC1, data.data()), cv::IMREAD_GRAYSCALE);
            Bytes y = pixels(*got[i]);
            REQUIRE(y.size() == want.total());
            CHECK(maxAbs(want, cv::Mat(want.size(), CV_8UC1, y.data())) <= 1);
        }
    };
    check(replay(source, [](auto& node) { node.setOutFrameType(Type::GRAY8); }), Type::GRAY8);
    check(replay(source), Type::YUV420p);
    if(!video) return;
    REQUIRE(fs::remove(dir / "rec/cam.mcap"));
    checkWithoutMetadata(replay(source), sent.size(), 48, 32);
}

TEST_CASE("the replay of a message recording gives the recorded messages") {
    const int kind = GENERATE(range(0, 4));
    Rand r(static_cast<unsigned>(kind) + 1);
    const auto level = levels[static_cast<unsigned>(r.integer(0, 5))];
    std::vector<std::shared_ptr<dai::Buffer>> sent;
    int64_t sequence = 0;
    std::chrono::nanoseconds t(1);
    for(int i = r.integer(1, 20); i > 0; --i) {
        if(kind == 0) {
            sent.push_back(randomFrame(r, Type::RAW16, 18, 10, sequence, t));
        } else if(kind == 1) {
            sent.push_back(jpegs(r, 16, 10, 1)[0]);
        } else if(kind == 2) {
            auto cloud = std::make_shared<dai::PointCloudData>();
            std::vector<dai::Point3f> points(2);
            for(auto& p : points) p = {static_cast<float>(r.real(-9, 9)), static_cast<float>(r.real(-9, 9)), static_cast<float>(r.real(-9, 9))};
            cloud->setPoints(points);
            sent.push_back(cloud);
        } else {
            auto imu = std::make_shared<dai::IMUData>();
            imu->packets.resize(static_cast<size_t>(r.integer(0, 3)));
            for(auto& p : imu->packets) {
                p.acceleroMeter.x = static_cast<float>(r.real(-9, 9));
                p.gyroscope.z = static_cast<float>(r.real(-9, 9));
                p.acceleroMeter.tsDevice.nsec = r.integer(0, 999);
            }
            sent.push_back(imu);
        }
        setCapture(r, *sent.back(), sequence, t);
        sequence += r.integer(1, 5);
        t += std::chrono::nanoseconds(r.integer(0, 1 << 30));
    }
    TempDir dir;
    writeMcap(dir / "x.mcap", sent, level);
    const auto got = playMessages(dir / "x.mcap");
    CAPTURE(kind, level);
    REQUIRE(got->size() == sent.size());
    const auto serial = [](const std::shared_ptr<dai::Buffer>& m) { return std::dynamic_pointer_cast<dai::ProtoSerializable>(m); };
    for(size_t i = 0; i < sent.size(); ++i) {
        serial(sent[i])->deserializeProto(serial(sent[i])->serializeProto());
        CHECK(got->at(i)->getDatatype() == sent[i]->getDatatype());
        CHECK(got->at(i)->getSequenceNum() == sent[i]->getSequenceNum());
        CHECK(serial(got->at(i))->serializeProto() == serial(sent[i])->serializeProto());
    }
}

TEST_CASE("a program without DepthAI can read a recorded .mcap file: the file has the schema of its messages") {
    const auto level = GENERATE(from_range(levels));
    CAPTURE(level);
    TempDir dir;
    Rand r(1);
    Frames sent;
    for(int i = 0; i < 4; ++i) sent.push_back(randomFrame(r, Type::GRAY8, 64, 48, 10 + 3 * i, 1s + i * 1ms));
    writeMcap(dir / "x.mcap", sent, level);

    mcap::McapReader reader;
    REQUIRE(reader.open((dir / "x.mcap").string()).ok());
    std::vector<int64_t> sequences;
    for(const auto& view : reader.readMessages()) {
        CHECK(view.channel->messageEncoding == "protobuf");
        CHECK(view.schema->encoding == "protobuf");
        CHECK(view.message.sequence == sequences.size());
        google::protobuf::FileDescriptorSet files;
        REQUIRE(files.ParseFromArray(view.schema->data.data(), static_cast<int>(view.schema->data.size())));
        google::protobuf::DescriptorPool pool;
        for(const auto& file : files.file()) REQUIRE(pool.BuildFile(file) != nullptr);
        const auto* type = pool.FindMessageTypeByName(view.schema->name);
        REQUIRE(type != nullptr);
        google::protobuf::DynamicMessageFactory factory;
        const std::unique_ptr<google::protobuf::Message> message(factory.GetPrototype(type)->New());
        REQUIRE(message->ParseFromArray(view.message.data, static_cast<int>(view.message.dataSize)));
        sequences.push_back(message->GetReflection()->GetInt64(*message, type->FindFieldByName("sequenceNum")));
    }
    CHECK(sequences == std::vector<int64_t>{10, 13, 16, 19});
    REQUIRE(reader.readSummary(mcap::ReadSummaryMethod::NoFallbackScan).ok());
    REQUIRE_FALSE(reader.chunkIndexes().empty());
    for(const auto& chunk : reader.chunkIndexes()) CHECK(chunk.compression == (level == Level::NONE ? "" : "lz4"));
}
TEST_CASE("a slower compression level makes a smaller .mcap file") {
    TempDir dir;
    Rand r(1);
    Frames sent;
    for(int i = 0; i < 2; ++i) {
        auto f = randomFrame(r, Type::GRAY8, 256, 256, i, 1s + i * 1ms);
        Bytes data(f->getData().size());
        for(auto& b : data) b = static_cast<uint8_t>(std::min({r.integer(0, 9), r.integer(0, 9), r.integer(0, 9)}));
        f->setData(data);
        sent.push_back(f);
    }
    uintmax_t last = ~static_cast<uintmax_t>(0);
    for(const auto level : levels) {
        const auto file = dir / (std::to_string(static_cast<int>(level)) + ".mcap");
        writeMcap(file, sent, level);
        CAPTURE(level, last);
        CHECK(fs::file_size(file) < last);
        last = fs::file_size(file);
    }
}
