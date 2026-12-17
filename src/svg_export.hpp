#pragma once

#include "document.hpp"

#include <iosfwd>

namespace cs {

// Export visible editable vectors as standalone SVG; reject visible raster content , non-normal blend modes or active live effects.
void export_vector_svg(Document& document, std::ostream& stream);

} // namespace cs
