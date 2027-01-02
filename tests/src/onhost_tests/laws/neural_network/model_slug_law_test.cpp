#include <depthai/modelzoo/Zoo.hpp>

#include "../../../helpers/law_test.hpp"
using dai::SlugComponents;

namespace {
bool same(const SlugComponents& a, const SlugComponents& b) {
    return a.teamName == b.teamName && a.modelSlug == b.modelSlug && a.modelVariantSlug == b.modelVariantSlug && a.modelRef == b.modelRef;
}
}  // namespace

TEST_CASE("split takes a model slug apart and merge puts it together again") {
    CHECK(same(SlugComponents::split("team/model:variant:ref"), {"team", "model", "variant", "ref"}));
    CHECK(same(SlugComponents::split("team/model:variant:ref:more"), {"team", "model", "variant", "ref"}));
    CHECK(same(SlugComponents::split(""), {}));
    CHECK(SlugComponents{"team", "model", "", "ref"}.merge() == "team/model:ref");
    Rand r(seeds(200));
    const auto text = [&](bool canBeEmpty) {
        const std::string letters = "abcXYZ019._- ";
        std::string s;
        for(int i = canBeEmpty && r.integer(0, 1) ? 0 : r.integer(1, 12); i > 0; --i) s += letters[r.integer(0, static_cast<int>(letters.size()) - 1)];
        return s;
    };
    SlugComponents c{text(true), text(false), text(true), text(true)};
    if(c.modelVariantSlug.empty()) c.modelRef.clear();
    const auto slug = (c.teamName.empty() ? "" : c.teamName + "/") + c.modelSlug + (c.modelVariantSlug.empty() ? "" : ":" + c.modelVariantSlug)
                      + (c.modelRef.empty() ? "" : ":" + c.modelRef);
    CAPTURE(slug);
    CHECK(c.merge() == slug);
    CHECK(same(SlugComponents::split(slug), c));
}
