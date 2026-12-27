#include "imgproc/Arith.hpp"

#include <catch2/catch_all.hpp>
#include <cmath>
#include <cstring>

#include "golden.hpp"

namespace {

namespace ip = dai::imgproc;
using dai::imgproc::Elem;
using golden::Plane;
using golden::Result;

Plane values(int w, int h, int ch, Elem e, int pad, std::uint64_t seed, int count, double step) {
    Plane p(w, h, ch, e, pad * static_cast<int>(dai::imgproc::elemSize(e)), seed * 7 + 1);
    golden::Rng g(seed);
    const std::size_t es = dai::imgproc::elemSize(e);
    for(int y = 0; y < h; ++y)
        for(int x = 0; x < w * ch; ++x) {
            const int k = g.below(64), v = g.below(count);
            std::uint8_t* at = p.row(y) + es * static_cast<std::size_t>(x);
            if(e == Elem::F32) {
                const float f = k == 0 ? std::nanf("") : k == 1 ? HUGE_VALF : k == 2 ? -0.0f : static_cast<float>(v * step);
                std::memcpy(at, &f, 4);
            } else if(e == Elem::S32) {
                std::memcpy(at, &v, 4);
            } else if(e == Elem::S16) {
                const auto s = static_cast<std::int16_t>(v - count / 2);
                std::memcpy(at, &s, 2);
            } else {
                *at = static_cast<std::uint8_t>(v);
            }
        }
    return p;
}

Plane output(int w, int h, int ch, Elem e, std::uint64_t seed) {
    return Plane(w, h, ch, e, 5 * static_cast<int>(dai::imgproc::elemSize(e)), seed * 7 + 2);
}

Result result(const Plane& p, const std::vector<std::uint8_t>& before) {
    Result r;
    r.add(p, before);
    return r;
}

std::vector<golden::Case> cases() {
    std::vector<golden::Case> out;
    const auto add = [&](const std::string& name, std::function<Result()> run) { out.push_back({"arith.g/" + name, std::move(run)}); };
    const struct {
        const char* name;
        Elem elem;
        ip::CmpOp op;
        double value;
        int count, w, h;
        double step;
    } compares[] = {{"u8-eq0", Elem::U8, ip::CmpOp::Eq, 0, 4, 67, 3, 1},
                    {"u8-ne2", Elem::U8, ip::CmpOp::Ne, 2, 4, 67, 3, 1},
                    {"u8-eq0-1x1", Elem::U8, ip::CmpOp::Eq, 0, 2, 1, 1, 1},
                    {"s32-eq3", Elem::S32, ip::CmpOp::Eq, 3, 5, 67, 3, 1},
                    {"f32-lt", Elem::F32, ip::CmpOp::Lt, 1.0 / 256, 300, 67, 3, 1.0 / 256},
                    {"f32-gt0", Elem::F32, ip::CmpOp::Gt, 0, 300, 67, 3, 1.0 / 256},
                    {"f32-ge", Elem::F32, ip::CmpOp::Ge, 1 - 1.0 / 256, 300, 67, 3, 1.0 / 256},
                    {"f32-gt0-large", Elem::F32, ip::CmpOp::Gt, 0, 300, 1920, 200, 1.0 / 256}};
    std::uint64_t seed = 1;
    for(const auto& c : compares) {
        add("compare/" + std::string(c.name), [c, seed] {
            const Plane a = values(c.w, c.h, 1, c.elem, 3, seed, c.count, c.step);
            Plane o = output(c.w, c.h, 1, Elem::U8, seed);
            const auto before = o.outside();
            ip::compare(a.view(), o.view(), c.op, c.value);
            return result(o, before);
        });
        ++seed;
    }
    add("compare/f32-le", [] {
        const Plane a = values(67, 3, 1, Elem::F32, 3, 20, 512, 0.5);
        Plane o = output(67, 3, 1, Elem::U8, 20);
        const auto before = o.outside();
        ip::compare(a.view(), o.view(), ip::CmpOp::Le, 100.5);
        return result(o, before);
    });
    for(int form = 0; form < 3; ++form)
        add("neural/" + std::to_string(form), [form] {
            Plane disparity = values(67, 3, 1, Elem::F32, 3, 21, 4000, 1.0 / 16);
            const Plane confidence = values(67, 3, 1, Elem::F32, 3, 22, 257, 1.0 / 256), edge = values(67, 3, 1, Elem::F32, 3, 23, 100, 0.125);
            Plane d16 = output(67, 3, 1, Elem::U16, 24), c8 = output(67, 3, 1, Elem::U8, 25), e8 = output(67, 3, 1, Elem::U8, 26);
            const auto before = disparity.outside(), b16 = d16.outside(), bc = c8.outside(), be = e8.outside();
            if(form == 0)
                ip::neuralMask(disparity.view(), confidence.view(), edge.view(), 100.0f / 255.0f, 5.0f);
            else
                ip::neuralOutputs(disparity.view(), confidence.view(), edge.view(), d16.view(), c8.view(), e8.view(), form == 2, 100.0f / 255.0f, 5.0f);
            Result r = result(disparity, before);
            if(form != 0) {
                r.add(d16, b16);
                r.add(c8, bc);
                r.add(e8, be);
            }
            return r;
        });
    const struct {
        const char* name;
        Elem elem;
        int ch, w, h, top, left, dw, dh;
        ip::Border border;
    } borders[] = {{"u8c1-constant", Elem::U8, 1, 67, 3, 1, 1, 69, 5, ip::Border::Constant},
                   {"s16c3-reflect", Elem::S16, 3, 37, 4, 3, 5, 46, 9, ip::Border::Reflect},
                   {"s16c3-reflect-1x1", Elem::S16, 3, 1, 1, 2, 2, 5, 5, ip::Border::Reflect},
                   {"s16c3-reflect-2x2", Elem::S16, 3, 2, 2, 3, 3, 8, 8, ip::Border::Reflect}};
    seed = 30;
    for(const auto& b : borders) {
        add("copy_make_border/" + std::string(b.name), [b, seed] {
            const Plane a = values(b.w, b.h, b.ch, b.elem, 3, seed, 1000, 1);
            Plane o = output(b.dw, b.dh, b.ch, b.elem, seed);
            const auto before = o.outside();
            ip::copyMakeBorder(a.view(), o.view(), b.top, b.left, b.border);
            return result(o, before);
        });
        ++seed;
    }
    for(int op = 0; op < 3; ++op)
        add("bitwise/" + std::to_string(op), [op] {
            const Plane a = values(67, 3, 1, Elem::U8, 3, 40, 256, 1), b = values(67, 3, 1, Elem::U8, 3, 41, 256, 1);
            Plane o = output(67, 3, 1, Elem::U8, 40);
            const auto before = o.outside();
            if(op == 2)
                ip::bitwiseNot(a.view(), o.view());
            else
                ip::bitwise(a.view(), b.view(), o.view(), static_cast<ip::BitwiseOp>(op));
            return result(o, before);
        });
    const struct {
        const char* name;
        Elem elem;
        int ch;
        std::array<double, 4> value;
        bool mask;
    } sets[] = {{"u8c1", Elem::U8, 1, {255, 0, 0, 0}, false},
                {"u8c2", Elem::U8, 2, {1, 2, 0, 0}, false},
                {"u8c3", Elem::U8, 3, {10, 20, 30, 0}, false},
                {"u8c4", Elem::U8, 4, {1, 2, 3, 4}, false},
                {"u16c1-zero", Elem::U16, 1, {0, 0, 0, 0}, false},
                {"f32c1-zero", Elem::F32, 1, {0, 0, 0, 0}, false},
                {"f32c2", Elem::F32, 2, {-1, -1, -1, -1}, false},
                {"f32c1-mask", Elem::F32, 1, {0, 0, 0, 0}, true}};
    seed = 50;
    for(const auto& s : sets) {
        add("set/" + std::string(s.name), [s, seed] {
            Plane o = values(4001, 2, s.ch, s.elem, 3, seed, 300, 0.5);
            const Plane mask = values(4001, 2, 1, Elem::U8, 3, seed + 100, 3, 1);
            const auto before = o.outside();
            ip::setTo(o.view(), s.value, s.mask ? mask.view() : ip::ConstImageView());
            return result(o, before);
        });
        ++seed;
    }
    for(const int ch : {1, 3})
        for(const int w : {67, 1000})
            add("copy_to/c" + std::to_string(ch) + "/" + std::to_string(w), [ch, w] {
                const Plane a = values(w, 3, ch, Elem::U8, 3, 60, 256, 1), mask = values(w, 3, 1, Elem::U8, 3, 61, 3, 1);
                Plane o = values(w, 3, ch, Elem::U8, 5, 62, 256, 1);
                const auto before = o.outside();
                ip::copyTo(a.view(), o.view(), mask.view());
                return result(o, before);
            });
    add("count_nonzero", [] {
        const Plane a = values(67, 3, 1, Elem::U8, 3, 70, 3, 1);
        const std::uint64_t n = ip::countNonZero(a.view());
        Result r;
        r.bytes.assign(reinterpret_cast<const std::uint8_t*>(&n), reinterpret_cast<const std::uint8_t*>(&n) + 8);
        return r;
    });
    add("reduce_max_rows", [] {
        const Plane a = values(67, 5, 1, Elem::U8, 3, 71, 256, 1);
        Plane o = output(67, 1, 1, Elem::U8, 71);
        const auto before = o.outside();
        ip::reduceMaxRows(a.view(), o.view());
        return result(o, before);
    });
    add("patch_nans", [] {
        Plane o = values(67, 3, 1, Elem::F32, 3, 72, 300, 0.5);
        const auto before = o.outside();
        ip::patchNaNs(o.view(), 0);
        return result(o, before);
    });
    for(int op = 0; op < 3; ++op)
        for(const bool inPlace : {true, false})
            add("f32/" + std::to_string(op) + (inPlace ? "/in-place" : "/out"), [op, inPlace] {
                Plane a = values(67, 3, 1, Elem::F32, 3, 80, 300, 0.25);
                const Plane b = values(67, 3, 1, Elem::F32, 3, 81, 4, 0.5);
                Plane o = output(67, 3, 1, Elem::F32, 80);
                Plane& target = inPlace ? a : o;
                const auto before = target.outside();
                ip::floatOp(a.view(), b.view(), target.view(), static_cast<ip::FloatOp>(op));
                return result(target, before);
            });
    for(const auto op : {ip::FloatOp::Add, ip::FloatOp::Min})
        add(std::string("f32_scalar/") + (op == ip::FloatOp::Add ? "add" : "min"), [op] {
            Plane a = values(67, 3, 1, Elem::F32, 3, 82, 300, 0.25);
            const auto before = a.outside();
            ip::floatOp(a.view(), op, op == ip::FloatOp::Add ? -3 : 1);
            return result(a, before);
        });
    for(const int ch : {1, 3})
        add("gain_u8/c" + std::to_string(ch), [ch] {
            Plane a = values(67, 3, ch, Elem::U8, 3, 90, 256, 1);
            const auto before = a.outside();
            ip::gainU8(a.view(), {1.1, 0.93, 1.02, 1.0});
            return result(a, before);
        });
    for(const int ch : {1, 3})
        add("accumulate_product/c" + std::to_string(ch), [ch] {
            const Plane a = values(67, 3, ch, Elem::U8, 3, 91, 256, 1), w = values(67, 3, 1, Elem::U8, 3, 92, 256, 1);
            Plane o = values(67, 3, ch, Elem::F32, 5, 93, 1000, 0.5);
            const auto before = o.outside();
            ip::accumulateProduct(a.view(), w.view(), o.view());
            return result(o, before);
        });
    return out;
}

}  // namespace

TEST_CASE("arith: the kernels equal the recorded OpenCV 4.11 hashes at each SIMD level", "[imgproc][arith]") {
    CHECK_THAT(golden::failures(cases(), DAI_IMGPROC_TEST_DATA_DIR "/arith.tsv"), Catch::Matchers::IsEmpty());
}

TEST_CASE("arith: forms without a caller throw with the function name", "[imgproc][arith]") {
    using Catch::Matchers::ContainsSubstring;
    Plane u16(8, 2, 1, Elem::U16, 0, 1), u8(8, 2, 1, Elem::U8, 0, 2), u8b(8, 2, 1, Elem::U8, 0, 3), f32(8, 2, 1, Elem::F32, 0, 4),
        f32x2(8, 2, 2, Elem::F32, 0, 5);
    Plane u8x2(8, 2, 2, Elem::U8, 0, 6), big(10, 4, 1, Elem::F32, 0, 7);
    REQUIRE_THROWS_WITH(ip::compare(u16.view(), u8.view(), ip::CmpOp::Eq, 0), ContainsSubstring("compare: wrong element type"));
    REQUIRE_THROWS_WITH(ip::compare(u8.view(), u8b.view(), ip::CmpOp::Eq, 0.5), ContainsSubstring("compare"));
    REQUIRE_THROWS_WITH(ip::bitwise(u16.view(), u16.view(), u8.view(), ip::BitwiseOp::And), ContainsSubstring("bitwise"));
    REQUIRE_THROWS_WITH(ip::setTo(f32x2.view(), {1, 2, 3, 4}, u8.view()), ContainsSubstring("setTo: wrong element type"));
    REQUIRE_THROWS_WITH(ip::copyTo(u8x2.view(), u8x2.view(), u8.view()), ContainsSubstring("copyTo: wrong element type"));
    REQUIRE_THROWS_WITH(ip::countNonZero(f32.view()), ContainsSubstring("countNonZero: wrong element type"));
    REQUIRE_THROWS_WITH(ip::copyMakeBorder(f32.view(), big.view(), 1, 1, ip::Border::Reflect), ContainsSubstring("copyMakeBorder: wrong element type"));
    REQUIRE_THROWS_WITH(ip::floatOp(f32.view(), ip::FloatOp::Mul, 2), ContainsSubstring("floatOp"));
    REQUIRE_THROWS_WITH(ip::gainU8(u8x2.view(), {1, 1, 1, 1}), ContainsSubstring("gainU8: wrong element type"));
}
