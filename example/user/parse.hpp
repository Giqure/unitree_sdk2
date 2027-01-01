#ifndef UNITREE_RULE_FILE_READER_HPP
#define UNITREE_RULE_FILE_READER_HPP

#include <algorithm>
#include <fstream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

class RuleFileReader
{
public:
    using Row = std::vector<std::string>;
    using Data = std::vector<Row>;

    explicit RuleFileReader(char delimiter = ':')
        : delimiter_(delimiter)
    {
    }

    Data read(const std::string& fileName) const
    {
        std::ifstream file(fileName);
        if (!file.is_open())
        {
            throw std::runtime_error("无法打开规则文件: " + fileName);
        }

        Data result;
        std::string line;
        while (std::getline(file, line))
        {
            if (!line.empty() && line.back() == '\r')
            {
                line.pop_back();
            }

            const auto hash = line.find('#');
            const auto slashes = line.find("//");
            const auto comment = std::min(hash, slashes);
            if (comment != std::string::npos)
            {
                line.erase(comment);
            }

            if (line.find_first_not_of(" \t") == std::string::npos)
            {
                continue;
            }

            result.push_back(split(line));
        }
        return result;
    }

private:
    char delimiter_;

    static std::string trim(std::string value)
    {
        const auto first = value.find_first_not_of(" \t");
        if (first == std::string::npos)
        {
            return {};
        }
        const auto last = value.find_last_not_of(" \t");
        return value.substr(first, last - first + 1);
    }

    Row split(const std::string& line) const
    {
        Row result;
        std::stringstream stream(line);
        std::string item;
        while (std::getline(stream, item, delimiter_))
        {
            result.push_back(trim(item));
        }
        return result;
    }
};

#endif
