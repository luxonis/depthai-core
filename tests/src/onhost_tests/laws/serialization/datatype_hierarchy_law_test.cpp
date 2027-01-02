#include "messages.hpp"
using dai::DatatypeEnum;

namespace {
struct Plain : dai::node::CustomThreadedNode<Plain> {
    void run() override {}
};
struct Row {
    std::string name;
    DatatypeEnum type;
    std::vector<bool> derivedFrom;
};
template <class T>
DatatypeEnum enumOf() {
    if constexpr(std::is_same_v<T, dai::Transformable>)
        return DatatypeEnum::Transformable;
    else {
        std::vector<uint8_t> metadata;
        DatatypeEnum type;
        T{}.serialize(metadata, type);
        return type;
    }
}
template <class T, class... Base>
Row rowOf(Types<Base...>) {
    return {typeid(T).name(), enumOf<T>(), {std::is_base_of_v<Base, T>...}};
}
template <class... T>
std::vector<Row> tableOf(Types<T...> all) {
    return {rowOf<T>(all)...};
}
}  // namespace

TEST_CASE("an input of a message class takes this class and the classes that are derived from it, and an input of ImgDetections also SpatialImgDetections") {
    HostPipeline p;
    const auto node = p.create<Plain>();
    dai::Node::Output out(*node, {"out"});
    dai::Node::Input in(*node, {"in"});
    const auto table = tableOf(Types<dai::ADatatype, dai::Transformable>{} + Messages{});
    std::set<DatatypeEnum> types;
    for(const auto& row : table) types.insert(row.type);
    CHECK(types.size() == static_cast<size_t>(DatatypeEnum::COUNT));
    CHECK(types.size() == table.size());
    for(size_t message = 2; message < table.size(); ++message) {
        out.setPossibleDatatypes({{table[message].type, false}});
        for(size_t base = 0; base < table.size(); ++base) {
            in.setPossibleDatatypes({{table[base].type, true}});
            const bool spatial = table[base].type == DatatypeEnum::ImgDetections && table[message].type == DatatypeEnum::SpatialImgDetections;
            if(out.canConnect(in) != (table[message].derivedFrom[base] || spatial)) FAIL_CHECK(table[message].name << " to " << table[base].name);
        }
    }
}
