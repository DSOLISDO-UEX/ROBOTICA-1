#ifndef ROOM_LAYOUT_H
#define ROOM_LAYOUT_H

#include "localization_types.h"
#include <Eigen/Geometry>
#include <algorithm>
#include <cctype>
#include <fstream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

// Known room polygon (corners in world frame, counter-clockwise) loaded from a CSV: id,x,y,type.
class RoomLayout
{
public:
    // Throws std::runtime_error on a missing file or fewer than 3 corners.
    explicit RoomLayout(const std::string &csv_path)
    {
        std::ifstream file(csv_path);
        if (!file.is_open())
        {
            throw std::runtime_error("RoomLayout: cannot open file: " + csv_path);
        }

        std::string line;
        while (std::getline(file, line))
        {
            // Strip comments and trim whitespace
            const auto comment_pos = line.find('#');
            if (comment_pos != std::string::npos)
                line.erase(comment_pos);

            const auto first = line.find_first_not_of(" \t\r\n");
            if (first == std::string::npos)
                continue;
            const auto last = line.find_last_not_of(" \t\r\n");
            line = line.substr(first, last - first + 1);

            std::stringstream ss(line);
            std::string tok_id, tok_x, tok_y, tok_type;
            if (!std::getline(ss, tok_id, ',') ||
                !std::getline(ss, tok_x, ',') ||
                !std::getline(ss, tok_y, ',') ||
                !std::getline(ss, tok_type, ','))
            {
                continue;
            }

            // Skip header row if present (e.g., "id,x,y,type")
            float x = 0.f, y = 0.f;
            try
            {
                x = std::stof(tok_x);
                y = std::stof(tok_y);
            }
            catch (const std::exception &)
            {
                continue;
            }

            // Trim and lowercase type token
            const auto t_first = tok_type.find_first_not_of(" \t\r\n");
            const auto t_last = tok_type.find_last_not_of(" \t\r\n");
            std::string type_str = (t_first == std::string::npos)
                                       ? ""
                                       : tok_type.substr(t_first, t_last - t_first + 1);
            std::transform(type_str.begin(), type_str.end(), type_str.begin(),
                           [](unsigned char c)
                           { return static_cast<char>(std::tolower(c)); });

            Corner c;
            c.p = Eigen::Vector2f(x, y);
            c.convex = (type_str != "concave" && type_str != "0" && type_str != "false");
            corners_.push_back(c);
        }

        if (corners_.size() < 3)
        {
            throw std::runtime_error("RoomLayout: fewer than 3 valid corners in: " + csv_path);
        }

        // Compute unit bisector = normalize(e1 + e2) along the two adjacent walls pointing away from the corner
        const size_t n = corners_.size();
        for (size_t i = 0; i < n; ++i)
        {
            const Eigen::Vector2f &prev_p = corners_[(i + n - 1) % n].p;
            const Eigen::Vector2f &curr_p = corners_[i].p;
            const Eigen::Vector2f &next_p = corners_[(i + 1) % n].p;

            const Eigen::Vector2f e1 = (prev_p - curr_p).normalized();
            const Eigen::Vector2f e2 = (next_p - curr_p).normalized();
            const Eigen::Vector2f sum = e1 + e2;

            if (sum.norm() > 1e-6f)
                corners_[i].bisector = sum.normalized();
            else
                corners_[i].bisector = Eigen::Vector2f(-e2.y(), e2.x());
        }
    }

    const std::vector<Corner> &corners() const { return corners_; }

    std::vector<LineSegment> walls() const
    {
        std::vector<LineSegment> result;
        const size_t n = corners_.size();
        result.reserve(n);
        for (size_t i = 0; i < n; ++i)
        {
            result.push_back(LineSegment{corners_[i].p, corners_[(i + 1) % n].p, 0});
        }
        return result;
    }

    Eigen::AlignedBox2f bounds() const
    {
        Eigen::AlignedBox2f box;
        for (const auto &c : corners_)
        {
            box.extend(c.p);
        }
        return box;
    }

private:
    std::vector<Corner> corners_;
};

#endif