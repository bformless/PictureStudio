#pragma once

#include "vector_detail.hpp"

namespace cs {
// Return the stored presentation or its semantically neutral default.
[[nodiscard]] inline ObjectAppearance current_object_appearance(const Graphic& object) {
    return object.object_appearance?*object.object_appearance:ObjectAppearance{};
}
// Summarize selected root presentations without treating a mixed value as a default.
struct RootPresentationSummary {
    std::optional<unsigned> opacity;
    std::optional<BlendMode> blend;
    std::optional<LiveEffects> effects;
    std::optional<bool> mask_linked;
    std::optional<unsigned> mask_feather;
    std::size_t count=0,min_effects=0,max_effects=0,mask_count=0;
};
// Accumulate one independent presentation without substituting defaults for mixed values.
inline void append_presentation_summary(RootPresentationSummary& out,const ObjectAppearance& a) {
    if (!out.count) {
        out.opacity=a.style.opacity;out.blend=a.style.blend;out.effects=a.style.effects;
        out.min_effects=out.max_effects=a.style.effects.size();
    } else {
        if (out.opacity && *out.opacity!=a.style.opacity) out.opacity.reset();
        if (out.blend && *out.blend!=a.style.blend) out.blend.reset();
        if (out.effects && *out.effects!=a.style.effects) out.effects.reset();
        out.min_effects=std::min(out.min_effects,a.style.effects.size());
        out.max_effects=std::max(out.max_effects,a.style.effects.size());
    }
    if (a.mask) {
        if (!out.mask_count) {out.mask_linked=a.linked;out.mask_feather=a.mask_feather;}
        else {
            if (out.mask_linked && *out.mask_linked!=a.linked) out.mask_linked.reset();
            if (out.mask_feather && *out.mask_feather!=a.mask_feather) out.mask_feather.reset();
        }
        ++out.mask_count;
    }
    ++out.count;
}
// A common mask property requires a mask on every selected target.
inline void finish_presentation_summary(RootPresentationSummary& out) {
    if (out.mask_count!=out.count) {out.mask_linked.reset();out.mask_feather.reset();}
}
// Inspect root-level effects; groups are isolated targets, not implicit leaf edits.
[[nodiscard]] inline RootPresentationSummary root_presentation_summary(std::span<const Graphic> objects,
        std::span<const std::size_t> ids) {
    validate_object_set(objects,ids);
    RootPresentationSummary out;
    for (const auto i:ids) append_presentation_summary(out,current_object_appearance(objects[i]));
    finish_presentation_summary(out);return out;
}
// Preflight every root before opening a batch presentation dialog.
inline void require_presentation_targets(std::span<const Graphic> objects,std::span<const std::size_t> ids) {
    validate_object_set(objects,ids);
    for (const auto i:ids) {
        require_object_editable(objects[i]);
        if (objects[i].live_text) throw std::invalid_argument("Linked text groups require a separate appearance workflow");
    }
}
// Apply one checked presentation edit to an isolated list; preserve masks and z-order.
// A null result means the edit has no semantic changes.
template<class Edit>
[[nodiscard]] inline std::optional<std::vector<Graphic>> edit_root_presentations(const std::vector<Graphic>& objects,
        std::span<const std::size_t> ids,Edit&& edit) {
    require_presentation_targets(objects,ids);
    std::optional<std::vector<Graphic>> next;
    for (const auto i:ids) {
        const auto before=current_object_appearance(objects[i]);auto after=before;
        edit(after);
        if (after.style==before.style && after.mask==before.mask && after.linked==before.linked && after.mask_feather==before.mask_feather) continue;
        if (!next) next=objects;
        (*next)[i]=set_object_appearance(objects[i],std::move(after));
    }
    if (next) validate_graphics(*next);
    return next;
}
// A root index and a stable group-member address in one layer.
struct PresentationTarget {std::size_t root;ObjectAddress address;};
// Validate disjoint, ordered addresses before any transaction.
inline void validate_addressed_targets(std::span<const Graphic> objects,std::span<const PresentationTarget> targets) {
    if (targets.empty() || targets.size()>max_graphics_per_layer) throw std::invalid_argument("Invalid presentation selection");
    const PresentationTarget* prev=nullptr;
    for (const auto& t:targets) {
        if (t.root>=objects.size() || t.address.size()>8U) throw std::invalid_argument("Invalid presentation address");
        if (prev && (t.root<prev->root || (t.root==prev->root &&
            (!(prev->address<t.address) || (prev->address.size()<=t.address.size() &&
            std::equal(prev->address.begin(),prev->address.end(),t.address.begin()))))))
            throw std::invalid_argument("Repeated, overlapping or unordered presentation targets");
        if (!object_at(objects[t.root],t.address)) throw std::invalid_argument("Invalid presentation address");
        prev=&t;
    }
}
// Describe the presentation and local/effective visibility of explicit selected targets.
struct PresentationInspection {
    RootPresentationSummary summary;
    std::size_t hidden=0,locked=0,effectively_hidden=0,effectively_locked=0;
};
// Inspect disjoint roots or descendants without granting edit access to locked targets.
[[nodiscard]] inline PresentationInspection inspect_presentations(std::span<const Graphic> objects,
        std::span<const PresentationTarget> targets) {
    validate_addressed_targets(objects,targets);
    PresentationInspection out;
    for (const auto& t:targets) {
        const auto* current=&objects[t.root];bool hidden=!current->visible,locked=current->locked;
        for (const auto i:t.address) {
            current=&current->children->at(i);
            hidden=hidden || !current->visible;locked=locked || current->locked;
        }
        out.hidden+=static_cast<std::size_t>(!current->visible);out.locked+=static_cast<std::size_t>(current->locked);
        out.effectively_hidden+=static_cast<std::size_t>(hidden);out.effectively_locked+=static_cast<std::size_t>(locked);
        append_presentation_summary(out.summary,current_object_appearance(*current));
    }
    finish_presentation_summary(out.summary);return out;
}
// Check editability for appearance mutations, excluding linked text containers.
inline void validate_addressed_presentations(std::span<const Graphic> objects,std::span<const PresentationTarget> targets) {
    validate_addressed_targets(objects,targets);
    for (const auto& t:targets) {
        const auto& root=objects[t.root];require_object_editable(root,t.address);
        const Graphic* current=&root;
        // Linked containers cannot own a presentation, but their independently painted runs can.
        for (const auto j:t.address) {
            current=&(*current->children)[j];
        }
        if (current->live_text) throw std::invalid_argument("Select linked text runs rather than the container");
    }
}
// Expand group selections in stack order. Linked guides remain independent geometry.
[[nodiscard]] inline std::vector<PresentationTarget> presentation_leaves(std::span<const Graphic> objects,
        std::span<const PresentationTarget> targets) {
    validate_addressed_targets(objects,targets);
    std::vector<PresentationTarget> result;
    std::size_t visited=0;
    // Keep Boolean operations atomic and never expose their private operands.
    const auto descend=[&](auto&& self,const Graphic& node,PresentationTarget& path)->void {
        if (++visited>max_graphics_per_layer || path.address.size()>8U)
            throw std::length_error("Presentation hierarchy exceeds the layer budget");
        if (node.kind!=GraphicKind::Group) {result.push_back(path);return;}
        const std::size_t first=node.live_text?1U:0U;
        if (!node.children || node.children->size()<=first) throw std::invalid_argument("Invalid presentation group");
        for (std::size_t i=first;i<node.children->size();++i) {
            path.address.push_back(i);self(self,node.children->at(i),path);path.address.pop_back();
        }
    };
    for (auto target:targets) descend(descend,*object_at(objects[target.root],target.address),target);
    validate_addressed_presentations(objects,result);
    return result;
}
// Set optional flags on disjoint roots and descendants as one atomic edit.
[[nodiscard]] inline bool set_addressed_object_states(std::vector<Graphic>& objects,
        std::span<const PresentationTarget> targets,std::optional<bool> visible,std::optional<bool> locked) {
    validate_addressed_targets(objects,targets);
    std::optional<std::vector<Graphic>> next;
    for (const auto& t:targets) {
        const auto& root=objects[t.root];const Graphic* current=&root;
        for (const auto j:t.address) {
            if (current->locked || !current->visible) throw std::invalid_argument("Show and unlock the containing group first");
            current=&current->children->at(j);
        }
        const bool v=visible.value_or(current->visible),l=locked.value_or(current->locked);
        if (v==current->visible && l==current->locked) continue;
        if (!next) next=objects;
        auto& staged=next->at(t.root);staged=set_object_state(staged,t.address,v,l);
    }
    if (!next) return false;
    validate_graphics(*next);objects.swap(*next);return true;
}
// Inspect only explicit disjoint targets, preserving mixed-value semantics.
[[nodiscard]] inline RootPresentationSummary addressed_presentation_summary(std::span<const Graphic> objects,
        std::span<const PresentationTarget> targets) {
    validate_addressed_presentations(objects,targets);
    RootPresentationSummary out;
    for (const auto& t:targets) append_presentation_summary(out,current_object_appearance(*object_at(objects[t.root],t.address)));
    finish_presentation_summary(out);return out;
}
// Stage root and descendant edits on a private immutable-tree snapshot.
// A failed edit cannot change the borrowed layer; preserve independent styles and masks.
template<class Edit>
[[nodiscard]] inline std::optional<std::vector<Graphic>> edit_addressed_presentations(const std::vector<Graphic>& objects,
        std::span<const PresentationTarget> targets,Edit&& edit) {
    validate_addressed_presentations(objects,targets);
    std::optional<std::vector<Graphic>> next;
    // Rebuild each changed ancestor once. A presentation cannot alter glyph or guide layout.
    const auto apply=[&](auto&& self,const Graphic& node,std::span<const PresentationTarget> range,
            std::size_t depth)->std::optional<Graphic> {
        if (range.front().address.size()==depth) {
            const auto before=current_object_appearance(node);auto after=before;
            edit(after);
            if (after.style==before.style && after.mask==before.mask && after.linked==before.linked &&
                after.mask_feather==before.mask_feather) return {};
            return set_object_appearance(node,std::move(after));
        }
        std::optional<std::vector<Graphic>> staged;
        while (!range.empty()) {
            const auto index=range.front().address[depth];std::size_t count=1;
            while (count<range.size() && range[count].address[depth]==index) ++count;
            if (auto changed=self(self,node.children->at(index),range.first(count),depth+1U)) {
                if (!staged) staged=*node.children;
                staged->at(index)=std::move(*changed);
            }
            range=range.subspan(count);
        }
        if (!staged) return {};
        auto result=group_graphic(std::move(*staged));
        result.live_text=node.live_text;result.object_appearance=node.object_appearance;
        result.visible=node.visible;result.locked=node.locked;
        return result;
    };
    while (!targets.empty()) {
        const auto root=targets.front().root;std::size_t count=1;
        while (count<targets.size() && targets[count].root==root) ++count;
        if (auto changed=apply(apply,objects[root],targets.first(count),0U)) {
            if (!next) next=objects;
            next->at(root)=std::move(*changed);
        }
        targets=targets.subspan(count);
    }
    if (next) validate_graphics(*next);
    return next;
}
// Snapshot any ordinary closed path at a checked stack address; retain its original object.
[[nodiscard]] inline VectorGeometryPtr addressed_mask_source(std::span<const Graphic> objects,const PresentationTarget& target) {
    if (target.root>=objects.size() || target.address.size()>8U) throw std::invalid_argument("Mask source address out of range");
    const auto* source=object_at(objects[target.root],target.address);
    if (!source) throw std::invalid_argument("Invalid mask source address");
    auto path=*source;if (path.kind!=GraphicKind::VectorPath) path=as_vector_path(std::move(path));
    if (!path.geometry || !path.geometry->all_closed()) throw std::invalid_argument("Mask source must have closed geometry");
    return ordinary_geometry(path.geometry);
}
// Snapshot an ordinary closed root path without deleting or restyling it.
[[nodiscard]] inline VectorGeometryPtr root_mask_source(std::span<const Graphic> objects,std::size_t index) {
    return addressed_mask_source(objects,{index,{}});
}
// Require every selected target to have a mask before applying a relative mask operation.
inline void require_root_masks(const RootPresentationSummary& summary) {
    if (!summary.count || summary.mask_count!=summary.count) throw std::invalid_argument("Every selected target needs an object mask");
}
// Validate and apply a common ordinal move or removal to an independent stack.
inline void move_or_remove_effect_stage(LiveEffects& list,std::size_t from,std::optional<std::size_t> to) {
    if (from>=list.size() || (to && *to>=list.size())) throw std::invalid_argument("Effect ordinal absent on a selected target");
    if (to) move_live_effect(list,from,*to);
    else list.erase(list.begin()+static_cast<std::ptrdiff_t>(from));
}
// Replace a compatible stage or append without copying any unrelated stage.
inline void edit_effect_stage(LiveEffects& list,std::optional<std::size_t> index,const LiveEffect& effect) {
    if (index && (*index>=list.size() || list[*index].spatial.has_value()!=effect.spatial.has_value()))
        throw std::invalid_argument("Selected effect stage is absent or incompatible");
    edit_live_effect(list,index.value_or(list.size()),effect);
}
// Toggle one ordinal or the entire stack without replacing its parameters.
inline void enable_effect_stage(LiveEffects& list,std::optional<std::size_t> index,bool enabled) {
    if (index) {
        if (*index>=list.size()) throw std::invalid_argument("Effect ordinal absent on a selected target");
        list[*index].enabled=enabled;
    } else for (auto& e:list) e.enabled=enabled;
}
// Move or remove the stage at a common ordinal while retaining each independent list.
[[nodiscard]] inline std::optional<std::vector<Graphic>> move_or_remove_root_effects(const std::vector<Graphic>& objects,
        std::span<const std::size_t> ids,std::size_t from,std::optional<std::size_t> to) {
    // Perform the same ordinal operation, never copy one object's stages onto another.
    return edit_root_presentations(objects,ids,[&](ObjectAppearance& a) {move_or_remove_effect_stage(a.style.effects,from,to);});
}
// Append to each root's own list, or replace a stage of the same kind at a common index.
[[nodiscard]] inline std::optional<std::vector<Graphic>> edit_root_effects(const std::vector<Graphic>& objects,
        std::span<const std::size_t> ids,std::optional<std::size_t> index,const LiveEffect& effect) {
    // Apply the same stage without overwriting independent earlier stages.
    return edit_root_presentations(objects,ids,[&](ObjectAppearance& a) {edit_effect_stage(a.style.effects,index,effect);});
}
// Set one existing stage's enabled flag, or all stages, without replacing settings.
[[nodiscard]] inline std::optional<std::vector<Graphic>> enable_root_effects(const std::vector<Graphic>& objects,
        std::span<const std::size_t> ids,std::optional<std::size_t> index,bool enabled) {
    // Stage each selected root using its own effect parameters.
    return edit_root_presentations(objects,ids,[&](ObjectAppearance& a) {enable_effect_stage(a.style.effects,index,enabled);});
}
// Remove effects only; retain individual opacity, blending and mask fields.
[[nodiscard]] inline std::optional<std::vector<Graphic>> clear_root_effects(const std::vector<Graphic>& objects,
        std::span<const std::size_t> ids) {
    // An empty stack is a semantic no-op.
    return edit_root_presentations(objects,ids,[](ObjectAppearance& a){a.style.effects.clear();});
}
// Move or remove an ordinal independently at each checked root or descendant address.
[[nodiscard]] inline std::optional<std::vector<Graphic>> move_or_remove_addressed_effects(const std::vector<Graphic>& objects,
        std::span<const PresentationTarget> targets,std::size_t from,std::optional<std::size_t> to) {
    // Stage the entire batch before publishing any changes.
    return edit_addressed_presentations(objects,targets,[&](ObjectAppearance& a){move_or_remove_effect_stage(a.style.effects,from,to);});
}
// Append or replace a compatible stage at disjoint root and descendant addresses.
[[nodiscard]] inline std::optional<std::vector<Graphic>> edit_addressed_effects(const std::vector<Graphic>& objects,
        std::span<const PresentationTarget> targets,std::optional<std::size_t> index,const LiveEffect& effect) {
    // The preview and commit paths use this exact operation.
    return edit_addressed_presentations(objects,targets,[&](ObjectAppearance& a){edit_effect_stage(a.style.effects,index,effect);});
}
// Toggle an existing ordinal at each selected address without replacing its parameters.
[[nodiscard]] inline std::optional<std::vector<Graphic>> enable_addressed_effects(const std::vector<Graphic>& objects,
        std::span<const PresentationTarget> targets,std::optional<std::size_t> index,bool enabled) {
    // A missing ordinal aborts the private transaction.
    return edit_addressed_presentations(objects,targets,[&](ObjectAppearance& a){enable_effect_stage(a.style.effects,index,enabled);});
}
} // namespace cs
