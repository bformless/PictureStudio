#pragma once

#include "image_input.hpp"
#include "scientific_raster.hpp"
#include "png_codec.hpp"
#include "netpbm_reader.hpp"
#include "qoi_codec.hpp"
#include "tga_codec.hpp"
#include "pat_header.hpp"

namespace cs {
// Return the exact native scalar sample spelling, never a derived display precision.
[[nodiscard]] inline std::string_view scientific_sample_name(bps::science::Sample sample){
    constexpr std::array<std::string_view,12> names{"uint8","uint16","uint32","uint64","int8","int16","int32","int64","float8 E5M2","float16","float32","float64"};
    const auto n=static_cast<unsigned>(sample);if(n<1U||n>names.size())throw std::invalid_argument("Invalid sample identifier");return names[n-1U];
}
// Show each supported managed text field without synthesizing absent values.
inline void append_managed_metadata(std::string& report,const ExportMetadata& metadata){
    for(std::size_t i=0;i<metadata.text.size();++i)if(!metadata.text[i].empty()){
        report+=ExportMetadata::names[i];report+=": ";report+=metadata.text[i];report+='\n';
    }
}
// Inspect supported portable headers; return no value when an installed decoder is needed.
[[nodiscard]] inline std::optional<std::string> native_image_metadata(const std::filesystem::path& path){
    std::ifstream in(path,std::ios::binary);if(!in)throw std::runtime_error("Cannot open image metadata source");
    const auto kind=probe_image_input(in,legacy_tga_suffix(path),fits_gzip_suffix(path),npz_suffix(path));
    switch(kind){
        case ImageInputKind::Fits:return bps::science::inspect_fits_metadata(path);
        case ImageInputKind::Numpy:{
            const auto members=bps::science::inspect_numpy_members(path);
            std::string report="NumPy primitive array header\n";
            if (!members.front().name.empty()) report+="Archive members: "+std::to_string(members.size())+"\n";
            for (const auto& member:members) {
                const auto& info=member.info;const auto l=info.layout;
                if (!member.name.empty()) {
                    // Escape arbitrary ZIP name bytes to keep control characters out of the report.
                    report+="Member: ";
                    constexpr char hex[]="0123456789ABCDEF";
                    for (const unsigned char c:member.name) {
                        if (c>=32U && c<=126U && c!='\\') report+=static_cast<char>(c);
                        else {report+="\\x";report+=hex[c>>4U];report+=hex[c&15U];}
                    }
                    report+="\nGlobal planes (1-based): "+std::to_string(member.first+1U)+".."+
                        std::to_string(member.first+info.planes)+"\n";
                }
                report+="Width: "+std::to_string(l.width)+"; height: "+std::to_string(l.height)+
                    "; native sample: "+std::string(scientific_sample_name(l.sample))+"\nShape: (";
                for(std::size_t i=0;i<info.shape.size();++i){if(i)report+=", ";report+=std::to_string(info.shape[i]);}
                if(info.shape.size()==1U)report+=",";
                report+=")\nStorage order: ";report+=info.fortran?"Fortran":"C";
                report+="; byte order: ";report+=bps::science::detail::width(l.sample)==1U?"not applicable":info.little?"little-endian":"big-endian";
                report+="\nImage planes: "+std::to_string(info.planes)+" (final two axes; leading axes in C order)\n";
                if (report.size()>4U*1024U*1024U) throw std::length_error("NumPy metadata report exceeds 4 MiB");
            }
            return report;
        }
        case ImageInputKind::Scientific:{
            const auto l=bps::science::inspect(path);
            return "Scientific monochrome header\nWidth: "+std::to_string(l.width)+"; height: "+std::to_string(l.height)+
                "; native sample: "+std::string(scientific_sample_name(l.sample))+"\nOnly the validated scalar layout is displayed.\n";
        }
        case ImageInputKind::Png:return read_png_metadata_report(path.wstring());
        case ImageInputKind::Netpbm:{
            const auto h=netpbm::read_header(in);
            constexpr std::array<std::string_view,6> layouts{"gray","gray/alpha","RGB","RGBA","CMYK","CMYK/alpha"};
            return "Netpbm P"+std::to_string(h.kind)+" header\nWidth: "+std::to_string(h.width)+"; height: "+std::to_string(h.height)+
                "; channels: "+std::to_string(h.depth)+"; MAXVAL: "+std::to_string(h.maxval)+"; layout: "+
                std::string(layouts.at(static_cast<std::size_t>(h.layout)))+"\nComments are not collected; raster data not inspected.\n";
        }
        case ImageInputKind::Qoi:{
            in.seekg(4);const auto w=qoi::word(in),h=qoi::word(in);const auto channels=qoi::byte(in),color=qoi::byte(in);
            if(!w||!h||(channels!=3U&&channels!=4U)||color>1U)throw std::invalid_argument("Invalid QOI metadata header");
            return "QOI header\nWidth: "+std::to_string(w)+"; height: "+std::to_string(h)+"; channels: "+std::to_string(channels)+
                "; 8-bit samples; colorspace: "+std::string(color==0U?"sRGB RGB, linear alpha":"linear")+"\nQOI has no standard embedded text metadata. Raster data not inspected.\n";
        }
        case ImageInputKind::Tga:{
            const auto h=tga::parse_header(tga::field<18>(in));if(!tga::valid_header(h))throw std::invalid_argument("Unsupported TGA header");
            std::string result="TGA header\nWidth: "+std::to_string(h.width)+"; height: "+std::to_string(h.height)+"; stored bits/pixel: "+std::to_string(h.depth)+
                "; type: "+std::to_string(h.type)+"; alpha attribute bits: "+std::to_string(h.attributes())+"\n";
            result+="Compression: ";result+=h.rle()?"RLE\n":"none\n";in.seekg(0);append_managed_metadata(result,tga::read_metadata(in));
            result+="Only managed TGA extension text fields are shown.\n";return result;
        }
        case ImageInputKind::Pat:{
            const auto h=pat::read_header(in);
            return "GIMP PAT v1\nWidth: "+std::to_string(h.width)+"; height: "+std::to_string(h.height)+"; channels: "+std::to_string(h.channels)+"; 8-bit samples\nPattern name: "+h.name+"\n";
        }
        case ImageInputKind::Project:case ImageInputKind::InkProject:return std::string("Native project container. Embedded layer metadata is not exposed by this file inspector.\n");
        default:return {};
    }
}
} // namespace cs
