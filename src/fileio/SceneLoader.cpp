#include "fileio/SceneLoader.hpp"
#include "core/Logger.hpp"
#include "core/constants.hpp"
#include "core/types.hpp"
#include <rapidjson/document.h>
#include <rapidjson/error/en.h>
#include <iostream>
#include <cstdio>
#include <stdexcept>
#include <fstream>
#include <sstream>
#include <map>


rapidjson::Document readJSON(const std::string& filename)
{
    // Read JSON into string
    std::ifstream ifs(filename);
    if (!ifs.is_open()) 
    {
        Logger::error("Could not open file: " + filename);
        throw std::runtime_error("Could not open file: " + filename);
    }
    std::stringstream buffer;
    buffer << ifs.rdbuf();
    std::string content = buffer.str();

    // Parse JSON
    rapidjson::Document doc;
    doc.Parse(content.c_str());

    if (doc.HasParseError()) 
    {
        Logger::error("Could not parse JSON file: " + filename 
            + ", error: " + rapidjson::GetParseError_En(doc.GetParseError()));
        throw std::runtime_error("Could not parse JSON file: " + filename 
            + ", error: " + rapidjson::GetParseError_En(doc.GetParseError()));
    }

    return doc;
}

// Helper function to split "start:end:step" for x position range
static std::vector<std::string> splitString(const std::string& s, char delim)
{
    std::vector<std::string> out;
    std::stringstream ss(s);
    std::string item;
    while (std::getline(ss, item, delim))
        out.push_back(item);
    return out;
}

std::vector<Particle> loadParticles(const std::string& filename) 
{
    std::vector<Particle> particles;

    auto doc = readJSON(filename);

    if (doc.HasMember("particles") && doc["particles"].IsArray()) 
    {
        const rapidjson::Value& pArray = doc["particles"];

        float half_width_m  = (Constants::RENDER_RES.width  * 0.5f) / Constants::PIXELS_PER_METER;
        float half_height_m = (Constants::RENDER_RES.height * 0.5f) / Constants::PIXELS_PER_METER;

        for (rapidjson::SizeType i = 0; i < pArray.Size(); i++) 
        {
            const rapidjson::Value& obj = pArray[i];

            // --- Validation ---
            if (!obj.HasMember("pos") || !obj["pos"].IsArray() || obj["pos"].Size() != 2)
                throw std::runtime_error("Invalid or missing position in " + filename);

            if (!obj.HasMember("vel") || !obj["vel"].IsArray() || obj["vel"].Size() != 2)
                throw std::runtime_error("Invalid or missing velocity in " + filename);

            if (!obj.HasMember("color") || !obj["color"].IsString())
                throw std::runtime_error("Invalid or missing color in " + filename);

            std::string color = obj["color"].GetString();
            if (!Constants::COLOR_MAP.contains(color))
                throw std::runtime_error("Unknown color: " + color);

            // --- Extract scalar fields ---
            float xvel        = obj["vel"][0].GetFloat();
            float yvel        = obj["vel"][1].GetFloat();
            float mass        = obj["mass"].GetFloat();
            float radius      = obj["radius"].GetFloat();
            float restitution = obj["restitution"].GetFloat();
            float mu          = obj["mu"].GetFloat();

            const auto& posVal = obj["pos"];

            // --- Expand X range if needed ---
            std::vector<float> xs;

            bool isRange = posVal[0].IsString() &&
                           std::string(posVal[0].GetString()).find(':') != std::string::npos;

            if (isRange)
            {
                std::string range = posVal[0].GetString();
                auto parts = splitString(range, ':');

                if (parts.size() != 3)
                    throw std::runtime_error("Invalid range syntax in pos: " + range);

                float start = std::stof(parts[0]);
                float end   = std::stof(parts[1]);
                float step  = std::stof(parts[2]);

                if (step == 0.0f)
                    throw std::runtime_error("Zero step in range syntax: " + range);

                if (start <= end)
                {
                    for (float x = start; x <= end + 1e-6f; x += step)
                        xs.push_back(x);
                }
                else
                {
                    for (float x = start; x >= end - 1e-6f; x -= step)
                        xs.push_back(x);
                }
            }
            else
            {
                xs.push_back(posVal[0].GetFloat());
            }

            float ypos = posVal[1].GetFloat();

            // --- Create particles for each expanded x ---
            for (float xpos : xs)
            {
                float x_m = xpos * half_width_m;
                float y_m = ypos * half_height_m;

                Particle p(
                    Eigen::Vector2f(x_m, y_m),
                    Eigen::Vector2f(xvel, yvel),
                    mass,
                    radius,
                    mu,
                    restitution,
                    Constants::COLOR_MAP.at(color)
                );

                particles.push_back(p);
            }
        }
    }

    return particles;
}


std::vector<RigidCircle> loadRigidCircles(const std::string& filename) 
{    
    std::vector<RigidCircle> rigid_circles;

    auto doc = readJSON(filename);

    // Extract Data
    if (doc.HasMember("rigid_circles") && doc["rigid_circles"].IsArray()) {
        const rapidjson::Value& rcArray = doc["rigid_circles"];

        // Used for later conversion of normalized position coordinates
        float half_width_m  = (Constants::RENDER_RES.width  * 0.5f) / Constants::PIXELS_PER_METER;
        float half_height_m = (Constants::RENDER_RES.height * 0.5f) / Constants::PIXELS_PER_METER;
        
        for (rapidjson::SizeType i = 0; i < rcArray.Size(); i++) {
            const rapidjson::Value& obj = rcArray[i];

            auto xpos = obj["pos"][0].GetFloat();
            auto ypos = obj["pos"][1].GetFloat();
            auto xvel = obj["vel"][0].GetFloat();
            auto yvel = obj["vel"][1].GetFloat();
            auto angle        = obj["angle"].GetFloat();
            auto omega        = obj["omega"].GetFloat();
            auto mass         = obj["mass"].GetFloat();
            auto inertia      = obj["inertia"].GetFloat();
            auto radius       = obj["radius"].GetFloat();
            auto restitution  = obj["restitution"].GetFloat();
            auto mu           = obj["mu"].GetFloat();
            std::string color = obj["color"].GetString();

            // Validate fields
            if (!obj.HasMember("pos") || !obj["pos"].IsArray() || obj["pos"].Size() != 2)
            {
                Logger::error("Invalid or missing position within " + filename);
                throw std::runtime_error("Invalid or missing position within " + filename); 
            }
            if (!obj.HasMember("vel") || !obj["vel"].IsArray() || obj["vel"].Size() != 2)
            {
                Logger::error("Invalid or missing velocity within " + filename);
                throw std::runtime_error("Invalid or missing velocity within " + filename); 
            }
            if (!obj.HasMember("color") || !obj["color"].IsString())
            {
                Logger::error("Invalid or missing color within " + filename);
                throw std::runtime_error("Invalid or missing color within " + filename); 
            }

            if (!Constants::COLOR_MAP.contains(color))
            {
                Logger::error("Unknown color: " + color + " within: " + filename);
                throw std::runtime_error("Unknown color: " + color + " within: " + filename);
            }

            // Input positions converted
            float x_m = xpos * half_width_m;
            float y_m = ypos * half_height_m;

            RigidCircle rc(
                Eigen::Vector2f(x_m, y_m),
                Eigen::Vector2f(xvel, yvel),
                angle,
                omega,
                mass,
                inertia,
                mu,
                restitution,
                Constants::COLOR_MAP.at(color),
                radius
            );

            rigid_circles.push_back(rc);
        }
    }

    return rigid_circles;
}