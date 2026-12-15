#pragma once
#include "planner.hpp"
#include <charconv>
#include <filesystem>
#include <fstream>
#include <string_view>

namespace onebot::catalog {
namespace disk=std::filesystem;

struct Entry {
    std::string file, tag;
    int level=0;
    std::uintmax_t bytes=0;
    disk::file_time_type modified{};
    bool operator==(Entry const&) const = default;
};

inline std::optional<Entry> identify(std::string const& file) {
    std::string_view s=file;
    if(!s.starts_with("level-") || !s.ends_with(".onebot") || s.size()<31) return {};
    s.remove_prefix(6);
    s.remove_suffix(7);
    if(s.size()<18 || s[s.size()-17]!='-') return {};
    auto id=s.substr(0,s.size()-17), hash=s.substr(s.size()-16);
    int level;
    auto parsed=std::from_chars(id.data(),id.data()+id.size(),level);
    if(parsed.ec!=std::errc{} || parsed.ptr!=id.data()+id.size() ||
       hash.find_first_not_of("0123456789abcdef")!=std::string_view::npos) return {};
    return Entry{file,std::string(hash.substr(0,8)),level};
}

inline std::optional<Entry> inspect(disk::path const& dir,std::string const& name) {
    auto entry=identify(name);
    if(!entry) return {};
    auto path=dir/name;
    std::error_code ec;
    if(!disk::is_regular_file(disk::symlink_status(path,ec)) || ec) return {};
    entry->bytes=disk::file_size(path,ec);
    if(ec) return {};
    entry->modified=disk::last_write_time(path,ec);
    if(ec) return {};
    return entry;
}

inline std::vector<Entry> list(disk::path const& dir, std::string const& current,
                                 std::error_code& ec) {
    std::vector<Entry> entries;
    for(disk::directory_iterator it(dir,ec),end; !ec && it!=end; it.increment(ec)) {
        auto raw=it->path().filename().native();
        if(std::any_of(raw.begin(),raw.end(),[](auto c){return unsigned(c)>127;})) continue;
        auto e=inspect(dir,std::string(raw.begin(),raw.end()));
        if(e) entries.push_back(*e);
    }
    std::sort(entries.begin(),entries.end(),[&](Entry const& a,Entry const& b){
        if((a.file==current)!=(b.file==current)) return a.file==current;
        if(a.modified!=b.modified) return a.modified>b.modified;
        return a.file<b.file;
    });
    return entries;
}

inline std::optional<Macro> read(disk::path const& dir,Entry const& entry) {
    if(entry.bytes>8*1024*1024 || inspect(dir,entry.file)!=entry) return {};
    std::ifstream input(dir/entry.file,std::ios::binary);
    std::string data(static_cast<std::size_t>(entry.bytes),'\0');
    if(!input.read(data.data(),static_cast<std::streamsize>(data.size()))) return {};
    return Macro::decode(data);
}

// Only the exact regular file shown at confirmation time can be removed.
// Backups, subdirectories and links are never catalog entries.
inline bool erase(disk::path const& dir,Entry const& entry) {
    if(inspect(dir,entry.file)!=entry) return false;
    std::error_code ec;
    return disk::remove(dir/entry.file,ec) && !ec;
}
}
