#pragma once
#include "cmyk_document.hpp"
#include <charconv>
#include "cleaner_passes.hpp"
// Include after the production portable Cleaner implementation (pmc and pattern_cleaner).
namespace cs::ink {
// Parse four ink caps and an optional independent alpha cap; zero freezes a channel.
[[nodiscard]] inline std::array<unsigned,5> channel_caps(std::string_view text,unsigned delta,bool has_alpha) {
    std::array<unsigned,5> caps{delta,delta,delta,delta,has_alpha?delta:0U};
    if (text.empty()) return caps;
    unsigned n=0;
    for (;;) {
        if (n>=(has_alpha?5U:4U)) throw std::invalid_argument("Wrong native channel cap count");
        const auto comma=text.find(',');const auto field=text.substr(0,comma);unsigned v=0;
        if (field.empty()) throw std::invalid_argument("Empty native channel cap");
        const auto parsed=std::from_chars(field.data(),field.data()+field.size(),v);
        if (parsed.ec!=std::errc{} || parsed.ptr!=field.data()+field.size() || v>254) throw std::invalid_argument("Native channel cap outside 0..254");
        caps[n++]=std::min(v,delta);
        if (comma==std::string_view::npos) break;
        text.remove_prefix(comma+1);
    }
    if (n<4) throw std::invalid_argument("Require C,M,Y,K and optional A caps");
    return caps;
}
// Track only net findings and the stages contributing to each final sample.
struct CleanLog {
    std::vector<std::uint8_t> stages;
    unsigned completed=0;
    // Filter a private proposal once, preserving protected samples and overlaps.
    void restrict_to(const State& source,std::vector<Sample>& result,unsigned scope) const {
        if (!scope || scope>3 || !completed || stages.size()!=result.size() || stages.size()!=source.pixels().size())
            throw std::invalid_argument("Invalid native Apply scope");
        for (std::size_t i=0;i<result.size();++i) if (!(stages[i]&scope)) result[i]=source.pixels()[i];
    }
};
// Return a native raster proposal; no RGB conversion is involved in either stage.
[[nodiscard]] inline std::vector<Sample> clean(const State& source,bool pixel,bool pattern,unsigned radius,unsigned delta,
    bool edit_alpha,double strength,std::string_view caps={},std::stop_token stop={},std::span<const std::uint8_t> selection={},
    cleaner::Repetition repeat={},CleanLog* log=nullptr) {
    repeat.validate();
    pattern_cleaner::checkpoint(stop);
    if ((!pixel && !pattern) || radius<1 || radius>32 || delta<1 || delta>254 || !cs::valid_half_percent(strength) ||
        (!selection.empty() && selection.size()!=source.pixels().size())) throw std::invalid_argument("Invalid native Cleaner parameters");
    const auto fmt=source.has_alpha()?pmc::Format::cmyka:pmc::Format::cmyk;
    std::vector<Sample> result(source.pixels().begin(),source.pixels().end());
    const auto limits=channel_caps(caps,delta,source.has_alpha());
    CleanLog pending;
    if (log) pending.stages.assign(result.size(),0);
    std::vector<Sample> before;
    for (unsigned pass=1;pass<=repeat.passes;++pass) {
        pattern_cleaner::checkpoint(stop);
        const bool compare=repeat.stop_unchanged && pass<repeat.passes;
        if (compare) before=result;
        if (pixel) {
            pmc::Options o;o.apply=true;o.radius=radius;o.group_span=radius;o.tolerance=delta;
            o.group_only=true;o.regional_groups=true;o.support_percent=100.0;o.edit_alpha=edit_alpha && source.has_alpha();
            o.channel_delta=limits;o.edit_alpha=o.edit_alpha && o.channel_delta[4]!=0;
            const pmc::Image im(source.width(),source.height(),fmt,std::move(result));
            auto r=pmc::Filter(o).run(im,nullptr,stop);result=std::move(r.cleaned);
            for (std::size_t i=0;i<result.size();++i) {
                if ((i&65535U)==0) pattern_cleaner::checkpoint(stop);
                if (!selection.empty() && !selection[i]) result[i]=source.pixels()[i];
                const auto prior=im.pixels()[i];
                if (prior==result[i]) continue;
                if (pass>1 && pattern) {
                    for (unsigned c=0;c<source.channels();++c) {
                        const auto a=channel(source.pixels()[i],c),b=channel(result[i],c);
                        if (std::max(a,b)-std::min(a,b)>limits[c]) {result[i]=prior;break;}
                    }
                }
                if (log && prior!=result[i]) pending.stages[i]|=1;
            }
        }
        if (pattern && strength>0.0) {
            // Each ink is a separate scalar signal; identical RGB triplets are only a filter adapter.
            // Do not derive inks from display RGB or mix K with the alpha channel.
            const auto plan=pattern_cleaner::simple_plan(pattern_cleaner::SimpleMode::pattern,pixel?std::min(radius,8U):radius,delta,false,strength);
            for (unsigned c=0;c<4;++c) {
                pattern_cleaner::checkpoint(stop);
                if (pixel && limits[c]==0U) continue;
                std::vector<cs::Pixel> plane(result.size());
                for (std::size_t i=0;i<result.size();++i) {
                    const auto p=result[i];const unsigned v=channel(p,c),a=source.has_alpha()?channel(p,4):255U;
                    plane[i]=cs::rgba(v,v,v,a);
                }
                const pattern_cleaner::Frame frame(static_cast<int>(source.width()),static_cast<int>(source.height()),std::move(plane));
                const auto next=pattern_cleaner::run_pipeline(frame,plan,stop,nullptr,nullptr,selection);
                const auto mask=Sample{255}<<(8U*c);
                for (std::size_t i=0;i<result.size();++i) {
                    if ((i&65535U)==0) pattern_cleaner::checkpoint(stop);
                    const auto value=static_cast<unsigned>(pattern_cleaner::channel(next.frame.pixels()[i],0));
                    // A combined-stage candidate must remain within the original native channel cap.
                    const auto old=channel(source.pixels()[i],c);
                    if (pixel && (value>old?value-old:old-value)>limits[c]) continue;
                    if (log && value!=channel(result[i],c)) pending.stages[i]|=2;
                    result[i]=(result[i]&~mask)|(Sample(value)<<(8U*c));
                }
            }
        }
        pending.completed=pass;
        if (compare && before==result) break;
    }
    if (log) {
        for (std::size_t i=0;i<result.size();++i) if (result[i]==source.pixels()[i]) pending.stages[i]=0;
        pattern_cleaner::checkpoint(stop);
        *log=std::move(pending);
    }
    pattern_cleaner::checkpoint(stop);return result;
}
} // namespace cs::ink
