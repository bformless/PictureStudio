#pragma once
#include "vector_detail.hpp"
#include <algorithm>
#include <array>
#include <optional>
#include <span>
#include <string>
#include <string_view>

namespace cs {

// Identify a root or a group descendant without exposing Boolean operands.
struct ObjectChoice {
    std::size_t root;ObjectAddress address;std::wstring label;
    // Compare the entire row, including its validated stack address.
    bool operator==(const ObjectChoice&) const=default;
};
// Resolve the row of a current root/descendant address without guessing an index.
[[nodiscard]] inline std::optional<std::size_t> object_choice_index(std::span<const ObjectChoice> rows,std::size_t root,std::span<const std::size_t> address) noexcept {
    for (std::size_t i=0;i<rows.size();++i)
        if (rows[i].root==root && std::ranges::equal(rows[i].address,address)) return i;
    return {};
}

// Enumerate document stack entries in stable preorder with bounded address depth.
[[nodiscard]] inline std::vector<ObjectChoice> object_choices(std::span<const Graphic> objects,bool descendants) {
    constexpr std::array<const wchar_t*,9> names{L"Line",L"Rectangle",L"Ellipse",L"Text",L"Path",L"Bezier",L"Vector path",L"Group",L"Boolean"};
    std::vector<ObjectChoice> result;result.reserve(objects.size());
    // Visit only selectable objects; compound Boolean operands remain private.
    const auto visit=[&](auto&& self,const Graphic& g,std::size_t root,ObjectAddress& path,bool hidden,bool locked)->void {
        if (result.size()>=max_graphics_per_layer || path.size()>8U) throw std::length_error("Object list exceeds budget");
        const auto kind=static_cast<unsigned>(g.kind);
        if (!kind || kind>names.size()) throw std::invalid_argument("Invalid object kind");
        std::wstring label(path.size()*2U,L' ');label+=std::to_wstring(root+1U);
        for (const auto i:path) label+=L"."+std::to_wstring(i+1U);
        label+=L"  ";label+=names[kind-1U];
        const auto generator=graphic_parametric_kind(g);
        if (generator!=ParametricKind::None && g.kind==GraphicKind::VectorPath) {
            const std::string_view name=parametric_name(generator);label+=L" - ";label.append(name.begin(),name.end());
        }
        label+=L" ("+std::to_wstring(g.bounds.x)+L","+std::to_wstring(g.bounds.y)+L"; "+std::to_wstring(g.bounds.w)+L" x "+std::to_wstring(g.bounds.h)+L")";
        if (!g.visible) label+=L" [hidden]";else if (hidden) label+=L" [ancestor hidden]";
        if (g.locked) label+=L" [locked]";else if (locked) label+=L" [ancestor locked]";
        result.push_back({root,path,std::move(label)});
        if (descendants && g.kind==GraphicKind::Group && g.children)
            for (std::size_t i=0;i<g.children->size();++i) {path.push_back(i);self(self,(*g.children)[i],root,path,hidden||!g.visible,locked||g.locked);path.pop_back();}
    };
    ObjectAddress path;
    for (std::size_t i=0;i<objects.size();++i) visit(visit,objects[i],i,path,false,false);
    return result;
}

} // namespace cs
