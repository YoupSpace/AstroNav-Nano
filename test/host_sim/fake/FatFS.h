#pragma once
#include "Arduino.h"
#include <map>
#include <memory>
#include <vector>
struct FSInfo { uint64_t totalBytes = 8000000; uint64_t usedBytes = 100000; };
struct MemFile { std::string data; bool dir = false; };
extern std::map<std::string, std::shared_ptr<MemFile>> gFs;
class File : public Stream {
 public:
  std::shared_ptr<MemFile> f; size_t pos = 0; std::string path; bool ok = false;
  std::vector<std::string> dirList; size_t dirIdx = 0;
  operator bool() const { return ok; }
  size_t write(uint8_t c) override { if (f) f->data += (char)c; return 1; }
  using Print::write;
  int available() override { return f && pos < f->data.size() ? (int)(f->data.size() - pos) : 0; }
  int read() override { return available() ? (uint8_t)f->data[pos++] : -1; }
  void close() { ok = false; }
  bool isDirectory() const { return f && f->dir; }
  const char *name() const { auto p = path.rfind('/'); return path.c_str() + (p == std::string::npos ? 0 : p + 1); }
  size_t size() const { return f ? f->data.size() : 0; }
  File openNextFile();
};
#include <vector>
class FatFSClass {
 public:
  bool begin() { return true; }
  void end() {}
  bool exists(const char *p) { return gFs.count(p) > 0; }
  bool mkdir(const char *p) { auto m = std::make_shared<MemFile>(); m->dir = true; gFs[p] = m; return true; }
  bool remove(const char *p) { return gFs.erase(p) > 0; }
  bool info(FSInfo &i) { i = FSInfo(); return true; }
  File open(const char *p, const char *mode) {
    File fl; fl.path = p;
    std::string m = mode;
    if (m == "r") { if (!gFs.count(p)) return fl; fl.f = gFs[p]; fl.ok = true;
      if (fl.f->dir) { std::string pre = std::string(p) + "/"; for (auto &kv : gFs) if (kv.first.rfind(pre, 0) == 0 && kv.first.find('/', pre.size()) == std::string::npos) fl.dirList.push_back(kv.first); }
      return fl; }
    if (m == "w" || !gFs.count(p)) gFs[p] = std::make_shared<MemFile>();
    fl.f = gFs[p]; fl.ok = true; return fl;
  }
};
inline File File::openNextFile() { File n; if (dirIdx < dirList.size()) { n.path = dirList[dirIdx++]; n.f = gFs[n.path]; n.ok = true; } return n; }
extern FatFSClass FatFS;
namespace fatfs { inline int f_setlabel(const char *) { return 0; } }
