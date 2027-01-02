#include <catch2/catch_test_macros.hpp>
#include <depthai/pipeline/Pipeline.hpp>
#include <depthai/pipeline/node/Stitching.hpp>

TEST_CASE("Stitching validates the planar projection settings", "[Stitching]") {
    dai::Pipeline pipeline(false);
    auto stitching = pipeline.create<dai::node::Stitching>();

    REQUIRE_NOTHROW(stitching->setMode(dai::node::Stitching::Mode::PLANAR_PROJECTION));
    REQUIRE(stitching->getMode() == dai::node::Stitching::Mode::PLANAR_PROJECTION);
    REQUIRE_FALSE(stitching->getPlane().has_value());
    REQUIRE_FALSE(stitching->getView().has_value());

    REQUIRE_THROWS(stitching->setPlane({0.0f, 0.0f, 100.0f}, {0.0f, 0.0f, 0.0f}));
    REQUIRE_NOTHROW(stitching->setPlane({0.0f, 0.0f, 100.0f}, {0.0f, -1.0f, 0.0f}));
    REQUIRE(stitching->getPlane()->normal.y == -1.0f);

    REQUIRE_THROWS(stitching->setMaxRange(-1.0f));
    REQUIRE_THROWS(stitching->setMinIncidenceAngle(90.0f));
    REQUIRE_THROWS(stitching->setMaxViewSize(0, 100));

    stitching->setMaxRange(5.0f, dai::LengthUnit::METER);
    REQUIRE(stitching->getMaxRange(dai::LengthUnit::CENTIMETER) == 500.0f);

    dai::node::Stitching::VirtualCamera view;
    view.width = 640;
    view.height = 480;
    view.intrinsics = {{{320.0f, 0.0f, 319.5f}, {0.0f, 320.0f, 239.5f}, {0.0f, 0.0f, 1.0f}}};
    REQUIRE_NOTHROW(stitching->setView(view));
    REQUIRE(stitching->getView()->width == 640);
    stitching->setViewAuto();
    REQUIRE_FALSE(stitching->getView().has_value());

    view.width = 0;
    REQUIRE_THROWS(stitching->setView(view));
}
