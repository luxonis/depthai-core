#pragma once
#include <typeindex>

#include "../../../helpers/law_test.hpp"
#include "depthai/common/Color.hpp"

namespace {
struct Filler {
    Rand& r;
    bool optionals = true;
    bool savable = false;
    size_t firstAlternative = 0;
    int scalars = 0;
    std::map<std::type_index, size_t> alternatives{};

    template <class T>
    void operator()(T& v) {
        if constexpr(nop::HasMemberList<T>::value)
            members(v, typename nop::MemberListTraits<T>::MemberList{});
        else if constexpr(std::is_same_v<T, bool>)
            v = savable ? r.integer(0, 1) == 1 : !v, ++scalars;
        else {
            static_assert(std::is_arithmetic_v<T> || std::is_enum_v<T>, "a new kind of field: add an overload");
            const T old = v;
            do v = value<T>();
            while(v == old);
            ++scalars;
        }
    }
    void operator()(std::string& v) {
        v = "text \"" + std::to_string(r.g()) + "\\\n\xC3\xA9";
        ++scalars;
    }
    void operator()(dai::Timestamp& t) {
        t.sec = r.integer(1, 1 << 30);
        t.nsec = r.integer(1, 999'999'999);
        scalars += 2;
    }
    void operator()(dai::Color& c) {
        for(float* v : {&c.r, &c.g, &c.b, &c.a}) *v = static_cast<float>(r.real(0, 1)), ++scalars;
    }
    template <class T>
    void flags(T& v) {
        members(v, typename nop::MemberListTraits<T>::MemberList{});
        v.normalized &= v.hasNormalized || !savable;
    }
    void operator()(dai::Point2f& v) {
        flags(v);
    }
    void operator()(dai::Size2f& v) {
        flags(v);
    }
    void operator()(dai::Rect& v) {
        flags(v);
    }
    void operator()(dai::RotatedRect& v) {
        (*this)(v.center), (*this)(v.size), (*this)(v.angle);
        if(savable) v.size.normalized = v.center.normalized, v.size.hasNormalized = v.center.hasNormalized;
    }
    void operator()(dai::ImgTransformation& t) {
        if(savable && r.integer(0, 3) == 0) return void(t = {});
        if(!savable) return members(t, nop::MemberListTraits<dai::ImgTransformation>::MemberList{});
        const std::vector<std::vector<float>> rotation{{-10 / 15.F, 2 / 15.F, 11 / 15.F}, {10 / 15.F, -5 / 15.F, 10 / 15.F}, {5 / 15.F, 14 / 15.F, 2 / 15.F}};
        dai::Extrinsics e(rotation, {}, dai::CameraBoardSocket::CAM_C, dai::LengthUnit::METER);
        (*this)(e.translation), (*this)(e.specTranslation), (*this)(e.toDeviceId);
        const auto f = static_cast<float>(r.real(100, 900));
        t = dai::ImgTransformation(static_cast<size_t>(r.integer(64, 4000)),
                                   static_cast<size_t>(r.integer(64, 3000)),
                                   {{{f, 0, 300.5F}, {0, f + 1, 200.25F}, {0, 0, 1}}},
                                   dai::CameraModel::Fisheye,
                                   {0.1F, -0.02F, 0.003F, static_cast<float>(r.real(-0.01, 0.01))},
                                   e);
        t.addRotation(static_cast<float>(r.real(1, 180)), {0.5F, 0.25F, true}).addPadding(r.integer(1, 9), 2, r.integer(1, 9), 4);
        t.addCrop(r.integer(1, 30), r.integer(1, 30), 64, 48).addScale(static_cast<float>(r.real(0.3, 3)), 1.5F);
        if(r.integer(0, 1)) t.addRotation(20, {30, 20}).addCrop(3, 4, 40, 30);
        ++scalars;
    }
    void operator()(std::monostate&) {}
    void operator()(nlohmann::json& v) {
        v = {{"name", "text"}, {"value", r.integer(0, 1000)}, {"list", {1, 2.5, nullptr}}};
    }
    void operator()(std::shared_ptr<dai::ADatatype>&) {}
    template <class T, size_t N>
    void operator()(std::array<T, N>& v) {
        for(auto& e : v) (*this)(e);
    }
    template <class A, class B>
    void operator()(std::pair<A, B>& v) {
        (*this)(v.first), (*this)(v.second);
    }
    template <class... T>
    void operator()(std::tuple<T...>& v) {
        std::apply([this](auto&... e) { ((*this)(e), ...); }, v);
    }
    template <class T>
    void operator()(std::optional<T>& v) {
        if(!optionals) return v.reset();
        (*this)(*(v = T{}));
    }
    template <class T>
    void operator()(std::vector<T>& v) {
        list(v);
    }
    template <class K, class T>
    void operator()(std::map<K, T>& v) {
        map(v, r.integer(1, 3));
    }
    template <class K, class T, class H>
    void operator()(std::unordered_map<K, T, H>& v) {
        map(v, 1);
    }
    template <class... T>
    void operator()(std::variant<T...>& v) {
        const size_t wanted = (firstAlternative + alternatives[typeid(v)]++) % sizeof...(T);
        size_t i = 0;
        ((i++ == wanted ? (*this)(v.template emplace<T>()) : void()), ...);
    }

   private:
    template <class T>
    T value() {
        if constexpr(std::is_floating_point_v<T>)
            return static_cast<T>(static_cast<float>(r.real(-1000, 1000)));
        else if constexpr(std::is_enum_v<T>)
            return static_cast<T>(std::is_convertible_v<T, int> ? r.integer(0, 1) : r.integer(1, 100));
        else
            return r.integer(0, 1) ? static_cast<T>(r.integer(0, 127)) : static_cast<T>((static_cast<uint64_t>(r.g()) << 32) | r.g());
    }
    template <class V>
    void list(V& v) {
        v.clear();
        v.resize(static_cast<size_t>(r.integer(1, 3)));
        for(auto& e : v) (*this)(e);
    }
    template <class M>
    void map(M& v, int n) {
        v.clear();
        for(; n > 0; --n) {
            typename M::key_type k{};
            (*this)(k);
            (*this)(v[k]);
        }
    }
    template <class T, class... P>
    void members(T& v, nop::MemberList<P...>) {
        ((*this)(*P::Resolve(&v)), ...);
    }
};

template <class... T>
struct Types {};
template <class... A, class... B>
Types<A..., B...> operator+(Types<A...>, Types<B...>) {
    return {};
}
template <class... A, class... B>
auto operator-(Types<A...>, Types<B...>) {
    const auto one = [](auto* a) {
        using A1 = std::remove_pointer_t<decltype(a)>;
        return std::conditional_t<(std::is_same_v<A1, B> || ...), Types<>, Types<A1>>{};
    };
    return (Types<>{} + ... + one(static_cast<A*>(nullptr)));
}
template <class F, class... T>
void forEachType(Types<T...>, F f) {
    (f(static_cast<T*>(nullptr)), ...);
}
}  // namespace
