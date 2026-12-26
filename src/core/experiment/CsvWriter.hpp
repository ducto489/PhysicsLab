#pragma once
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <locale>
#include <string>

namespace lab {
// The caller supplies the columns and writes one or more rows per sample.
class CsvWriter {
    std::ofstream file_;

  public:
    CsvWriter(const std::filesystem::path &path, const std::string &header) {
        if (path.empty())
            return;
        if (path.has_parent_path())
            std::filesystem::create_directories(path.parent_path());
        file_.exceptions(std::ios::failbit | std::ios::badbit);
        file_.open(path);
        file_.imbue(std::locale::classic());
        file_ << std::setprecision(17) << header << '\n';
    }
    template <class WriteRows> void sample(WriteRows writeRows) {
        if (file_.is_open())
            writeRows(file_);
    }
    void close() {
        if (file_.is_open())
            file_.close();
    }
};
} // namespace lab
