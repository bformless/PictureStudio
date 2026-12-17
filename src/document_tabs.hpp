#pragma once

#include "document.hpp"
#include "workspace_guides.hpp"
#include "raster_clone_brush.hpp"
#include <algorithm>
#include <array>
#include <filesystem>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <type_traits>
#include <vector>

namespace cs {
// Own the document-specific state while its tab is inactive. Raster history is
// retained in the Document; display caches and in-flight gestures are not stored.
struct DocumentTabState {
    std::unique_ptr<Document> document;
    std::wstring path;
    unsigned source_frame=0,source_frames=1;
    std::vector<std::filesystem::path> protected_sources;
    WorkspaceGuides guides;
    std::vector<LayerFolderPath> collapsed_folders;
    CloneSourcePtr clone_source;
    CloneSampling clone_sampling=CloneSampling::Snapshot;
    bool clone_aligned=false;
    std::optional<Point> clone_anchor;
    double zoom=1.0;
    int origin_x=24,origin_y=24;
    int grid_x=16,grid_y=16;
    unsigned clone_opacity=255U,clone_hardness=100U;
    bool dirty=false,save_as=true,grid_visible=false,grid_snap=false,guides_visible=true,guides_snap=true;
};
static_assert(std::is_nothrow_move_constructible_v<DocumentTabState> && std::is_nothrow_move_assignable_v<DocumentTabState>);

// Keep one empty slot for the active editor state and at most seven parked
// documents. All checked publication operations move ownership without allocation.
class DocumentTabs {
public:
    static constexpr std::size_t capacity=8;
    // Maximum tab count includes the active tab.
    [[nodiscard]] std::size_t size() const noexcept {return size_;}
    // Index of the state currently held by the editor.
    [[nodiscard]] std::size_t active() const noexcept {return active_;}
    // Borrow an inactive state; null denotes active or out-of-range.
    [[nodiscard]] const DocumentTabState* parked(std::size_t i) const noexcept {
        return i<size_ && slots_[i]?&*slots_[i]:nullptr;
    }
    // Validate insertion before the caller moves its active state into the bank.
    void require_capacity() const {
        if (size_>=capacity) throw std::length_error("At most eight document tabs are supported");
    }
    // Add a new empty active slot, parking the old document.
    void add(DocumentTabState&& current) {
        require_capacity();require_state(current);slots_[active_].emplace(std::move(current));active_=size_++;
    }
    // Exchange ownership with another tab in constant time.
    [[nodiscard]] DocumentTabState activate(std::size_t index,DocumentTabState&& current) {
        if (index>=size_ || index==active_ || !slots_[index]) throw std::out_of_range("Invalid inactive document tab");
        require_state(current);auto next=std::move(*slots_[index]);slots_[index].reset();
        slots_[active_].emplace(std::move(current));active_=index;return next;
    }
    // Remove an already approved active tab and return its nearest neighbor.
    [[nodiscard]] DocumentTabState close_active() {
        if (size_<=1) throw std::logic_error("The last tab must close the editor or be replaced");
        const auto neighbor=active_+1U<size_?active_+1U:active_-1U;
        auto next=std::move(*slots_[neighbor]);slots_[neighbor].reset();
        for (std::size_t i=active_+1U;i<size_;++i) slots_[i-1U]=std::move(slots_[i]);
        slots_[--size_].reset();active_=std::min(active_,size_-1U);return next;
    }
private:
    // Every parked state owns exactly one live document.
    static void require_state(const DocumentTabState& state) {
        if (!state.document) throw std::invalid_argument("Missing parked document");
    }
    std::array<std::optional<DocumentTabState>,capacity> slots_{};
    std::size_t size_=1,active_=0;
};
} // namespace cs
