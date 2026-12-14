// Copyright (c) 2026 UltiMaker
// CuraEngine is released under the terms of the AGPLv3 or higher.

#include "communication/arcus/ArcusCommunication.h"

#include <array>
#include <cmath>
#include <filesystem>
#include <fstream>

#include <gtest/gtest.h>

#include "Application.h"
#include "ExtruderTrain.h"
#include "Mesh.h"
#include "MeshGroup.h"
#include "Slice.h"
#include "types/Coord_t.h"

// NOLINTBEGIN(*-magic-numbers)
namespace curaengine
{
using namespace communication::arcus;
using namespace types;
using namespace types::geometry;
using namespace utils;

/*
 * Fixture that sets up a slice, and gives access to the functions that read the messages from Cura.
 */
class ArcusCommunicationPrivateTest : public testing::Test
{
public:
    void SetUp() override
    {
        Application::getInstance().current_slice_ = std::make_shared<Slice>();
    }

    static Scene& scene()
    {
        return Application::getInstance().current_slice_->scene;
    }

    static void readGlobalSettingsMessage(const ::cura::proto::SettingList& message)
    {
        ArcusCommunication::readGlobalSettingsMessage(message, scene().settings);
    }

    static void readExtruderSettingsMessage(const google::protobuf::RepeatedPtrField<::cura::proto::Extruder>& messages)
    {
        ArcusCommunication::readExtruderSettingsMessage(messages, scene());
    }

    static void readMeshGroupMessage(const ::cura::proto::MeshGroup& message)
    {
        ArcusCommunication::readMeshGroupMessage(message, scene());
    }

    static void readObjectMessage(const ::cura::proto::Object& message)
    {
        ArcusCommunication::readObjectMessage(message, scene().extruders, *scene().getMeshGroups().back());
    }

    /*
     * Settings need to be loaded into different Protobuf-objects during
     * different tests.
     */
    template<typename T>
    void loadTestSettings(const std::string& filename, T* p_settings, std::unordered_map<std::string, std::string>* p_raw_settings)
    {
        T& settings = *p_settings;
        std::unordered_map<std::string, std::string>& raw_settings = *p_raw_settings;

        std::ifstream test_settings_file(filename);
        ASSERT_TRUE(test_settings_file.is_open());

        std::string line;
        while (std::getline(test_settings_file, line))
        {
            size_t pos = line.find_first_of('=');
            if (line.size() < 3 || pos == std::string::npos) // <<- Whitespace, etc.
            {
                continue;
            }

            const std::string key = line.substr(0, pos);
            const std::string value = line.substr(pos + 1, std::string::npos);

            raw_settings.insert({ key, value });

            ::cura::proto::Setting* entry = settings.add_settings();
            entry->set_name(key);
            entry->set_value(value);
        }
        test_settings_file.close();
        EXPECT_FALSE(raw_settings.empty());
        EXPECT_EQ(static_cast<size_t>(settings.settings_size()), raw_settings.size());
    }
};

TEST_F(ArcusCommunicationPrivateTest, ReadGlobalSettingsMessage)
{
    // Read 'real-life' global settings from file:

    ::cura::proto::SettingList global_settings;
    std::unordered_map<std::string, std::string> raw_settings;
    const auto settings_res = std::filesystem::path(__FILE__).parent_path().parent_path().append("test_global_settings.txt").string();
    loadTestSettings(settings_res, &global_settings, &raw_settings);

    // The call it's actually all about:
    readGlobalSettingsMessage(global_settings);

    // Check if they are equal in general:
    const auto& settings = Application::getInstance().current_slice_->scene.settings;
    for (const auto& entry : raw_settings)
    {
        EXPECT_EQ(settings.get<std::string>(entry.first), entry.second);
    }
}

TEST_F(ArcusCommunicationPrivateTest, ReadSingleExtruderSettingsMessage)
{
    google::protobuf::RepeatedPtrField<::cura::proto::Extruder> messages; // Construct a message.

    // Test with one extruder.
    ::cura::proto::Extruder* extruder_message = messages.Add();
    extruder_message->set_id(0);

    // Fill the extruder with settings.
    ::cura::proto::SettingList* extruder_settings = extruder_message->mutable_settings();
    ::cura::proto::Setting* setting = extruder_settings->add_settings();
    setting->set_name("test_setting");
    const std::string setting_value = "You put the 'sexy' in 'dyslexic'.";
    setting->set_value(setting_value);

    Application::getInstance().current_slice_->scene.settings.add("machine_extruder_count", "1");
    // Run the call that we're testing.
    readExtruderSettingsMessage(messages);

    ASSERT_EQ(size_t(1), Application::getInstance().current_slice_->scene.extruders.size()) << "Reading the extruders must construct the correct amount of extruders in the scene.";
    EXPECT_EQ(setting_value, Application::getInstance().current_slice_->scene.extruders[0].settings_.get<std::string>("test_setting"));
}

TEST_F(ArcusCommunicationPrivateTest, ReadMultiExtruderSettingsMessage)
{
    google::protobuf::RepeatedPtrField<::cura::proto::Extruder> messages; // Construct a message.

    // Test with two extruders.
    ::cura::proto::Extruder* second_extruder = messages.Add(); // Out of order on purpose.
    second_extruder->set_id(1);
    ::cura::proto::Extruder* first_extruder = messages.Add();
    first_extruder->set_id(0);

    // Give a different value for each extruder.
    ::cura::proto::SettingList* first_extruder_settings = first_extruder->mutable_settings();
    ::cura::proto::Setting* first_setting = first_extruder_settings->add_settings();
    first_setting->set_name("What extruder are you?");
    first_setting->set_value("First");
    ::cura::proto::SettingList* second_extruder_settings = second_extruder->mutable_settings();
    ::cura::proto::Setting* second_setting = second_extruder_settings->add_settings();
    second_setting->set_name("What extruder are you?");
    second_setting->set_value("Second");

    Application::getInstance().current_slice_->scene.settings.add("machine_extruder_count", "2");
    // Run the call that we're testing.
    readExtruderSettingsMessage(messages);

    ASSERT_EQ(size_t(2), Application::getInstance().current_slice_->scene.extruders.size()) << "Reading the extruders must construct the correct amount of extruders in the scene.";
    EXPECT_EQ(std::string("First"), Application::getInstance().current_slice_->scene.extruders[0].settings_.get<std::string>("What extruder are you?"));
    EXPECT_EQ(std::string("Second"), Application::getInstance().current_slice_->scene.extruders[1].settings_.get<std::string>("What extruder are you?"));
}

TEST_F(ArcusCommunicationPrivateTest, ReadMeshGroupMessage)
{
    // Setup:
    ::cura::proto::MeshGroup mesh_group_message;
    ::cura::proto::Object mesh_message;
    Application::getInstance().current_slice_->scene.extruders.push_back(ExtruderTrain(0, nullptr)); // We do need the extruder to be declared first

    // - Load 'global' settings:
    std::unordered_map<std::string, std::string> raw_settings;
    const auto settings_res = std::filesystem::path(__FILE__).parent_path().parent_path().append("test_global_settings.txt").string();
    loadTestSettings(settings_res, &mesh_group_message, &raw_settings);

    // - Create mesh-message-mesh:
    ::cura::proto::Object* mesh = &mesh_message;

    // - - Read cube vertices from a test-file, then add to message:
    std::ifstream cube_verts_file(std::filesystem::path(__FILE__).parent_path().parent_path().append("cube_vertices.txt").string());
    ASSERT_TRUE(cube_verts_file.is_open());

    std::vector<float> raw_vertices;

    float next;
    while (cube_verts_file >> next)
    {
        raw_vertices.push_back(next);
    }
    cube_verts_file.close();
    ASSERT_EQ(raw_vertices.size() % 3, 0);
    ASSERT_FALSE(raw_vertices.empty());

    // (NOTE: *Don't* replace the below by strncopy, direct call to constructor, etc. in any way. We need to pass '/0' inside the string.
    // Blame protobuf!)
    const size_t num_str = sizeof(float) * raw_vertices.size();
    auto* data = reinterpret_cast<uint8_t*>(raw_vertices.data());
    std::string verts_as_str;
    verts_as_str.assign(num_str, ' ');
    for (size_t i_char = 0; i_char < num_str; ++i_char)
    {
        verts_as_str[i_char] = data[i_char];
    }
    mesh->set_vertices(verts_as_str);

    // - - Add settings to the mesh:
    std::map<std::string, std::string> mesh_settings = {
        { "extruder_nr", "0" },     { "center_object", "1" }, { "mesh_position_x", "0" }, { "mesh_position_y", "0" },
        { "mesh_position_z", "0" }, { "infill_mesh", "0" },   { "cutting_mesh", "0" },    { "anti_overhang_mesh", "0" },
    };
    for (std::pair<std::string, std::string> key_value : mesh_settings)
    {
        ::cura::proto::Setting* entry = mesh->add_settings();
        entry->set_name(key_value.first);
        entry->set_value(key_value.second);
    }

    // The call it's actually all about:
    readMeshGroupMessage(mesh_group_message);
    readObjectMessage(mesh_message);

    // Checks:
    ASSERT_FALSE(scene().getMeshGroups().empty());

    auto& meshes = scene().getMeshGroups()[0]->meshes;
    ASSERT_FALSE(meshes.empty());

    auto& vertices = meshes[0].vertices_;
    ASSERT_FALSE(vertices.empty());
    ASSERT_EQ(vertices.size(), size_t(8)); // A cube should have 8 unique vertices.
    ASSERT_EQ(meshes[0].faces_.size(), size_t(12)); // A cube should have 12 tri-s (2 for each 6 sides of the dice).

    // Distances should be the same:

    // - First, collect AABBoxes:
    std::array<coord_t, 3> raw_min_coords = { std::numeric_limits<coord_t>::max(), std::numeric_limits<coord_t>::max(), std::numeric_limits<coord_t>::max() };
    std::array<coord_t, 3> raw_max_coords = { std::numeric_limits<coord_t>::min(), std::numeric_limits<coord_t>::min(), std::numeric_limits<coord_t>::min() };
    const size_t num_vertex = raw_vertices.size();
    for (size_t i_coord = 0; i_coord < num_vertex; ++i_coord)
    {
        auto micrometers = static_cast<coord_t>(std::llrintf(raw_vertices[i_coord] * 1000.F));
        raw_min_coords[i_coord % 3] = std::min(micrometers, raw_min_coords[i_coord % 3]);
        raw_max_coords[i_coord % 3] = std::max(micrometers, raw_max_coords[i_coord % 3]);
    }

    std::array<coord_t, 3> min_coords = { std::numeric_limits<coord_t>::max(), std::numeric_limits<coord_t>::max(), std::numeric_limits<coord_t>::max() };
    std::array<coord_t, 3> max_coords = { std::numeric_limits<coord_t>::min(), std::numeric_limits<coord_t>::min(), std::numeric_limits<coord_t>::min() };
    for (const auto& vertex : vertices)
    {
        min_coords[0] = std::min(vertex.p_.x_, min_coords[0]);
        min_coords[1] = std::min(vertex.p_.y_, min_coords[1]);
        min_coords[2] = std::min(vertex.p_.z_, min_coords[2]);
        max_coords[0] = std::max(vertex.p_.x_, max_coords[0]);
        max_coords[1] = std::max(vertex.p_.y_, max_coords[1]);
        max_coords[2] = std::max(vertex.p_.z_, max_coords[2]);
    }

    // - Then, just compare:
    for (int i = 0; i < 3; ++i)
    {
        EXPECT_EQ(max_coords[i] - min_coords[i], raw_max_coords[i] - raw_min_coords[i]);
    }
}

} // namespace curaengine
// NOLINTEND(*-magic-numbers)
