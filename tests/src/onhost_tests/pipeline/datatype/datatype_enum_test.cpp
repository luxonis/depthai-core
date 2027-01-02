#include <catch2/catch_all.hpp>

#include "depthai/pipeline/datatype/DatatypeEnum.hpp"

TEST_CASE("DatatypeEnum hierarchy is complete for all enum values", "[datatype][hierarchy]") {
    using dai::DatatypeEnum;
    const auto enumCount = static_cast<int>(DatatypeEnum::COUNT);
    for(int i = 0; i < enumCount; ++i) {
        const auto dt = static_cast<DatatypeEnum>(i);

        INFO("DatatypeEnum raw value: " << i);

        REQUIRE_NOTHROW((void)dai::isDatatypeSubclassOf(dt, DatatypeEnum::ADatatype));

        if(dt != DatatypeEnum::ADatatype) {
            REQUIRE(dai::isDatatypeSubclassOf(DatatypeEnum::ADatatype, dt));
        }

        if(dt != DatatypeEnum::ADatatype && dt != DatatypeEnum::Buffer) {
            REQUIRE(dai::isDatatypeSubclassOf(DatatypeEnum::Buffer, dt));
        }
    }
}
