#include "depthai/pipeline/datatype/LensHealthReport.hpp"

namespace dai {

LensHealthReport::~LensHealthReport() = default;

void LensHealthReport::serialize(std::vector<std::uint8_t>& metadata, DatatypeEnum& datatype) const {
    metadata = utility::serialize(*this);
    datatype = getDatatype();
}

}  // namespace dai
