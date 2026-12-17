// Copyright (c) 2024 UltiMaker
// CuraEngine is released under the terms of the AGPLv3 or higher

#include "communication/arcus/ArcusCommunication.h"

#ifdef SENTRY_URL
#ifdef _WIN32
#if ! defined(NOMINMAX)
#define NOMINMAX
#endif
#if ! defined(WIN32_LEAN_AND_MEAN)
#define WIN32_LEAN_AND_MEAN
#endif
#endif
#include <sentry.h>
#endif

#include <Arcus/Socket.h>
#include <array>
#include <chrono>
#include <thread>
#include <type_traits>
#include <unordered_map>

#include <fmt/format.h>
#include <spdlog/details/os.h>
#include <spdlog/spdlog.h>

#include "Application.h"
#include "Cura.pb.h"
#include "ExtruderTrain.h"
#include "FffProcessor.h"
#include "PrintFeatureType.h"
#include "Slice.h"
#include "communication/arcus/Listener.h"
#include "communication/arcus/PathCompiler.h"
#include "communication/arcus/SliceDataStruct.h"
#include "plugins/Slots.h"
#include "types/LayerIndex.h"
#include "types/Velocity.h"
#include "types/geometry/Matrix4x3D.h"
#include "types/geometry/Point2F.h"
#include "types/geometry/Point3F.h"
#include "utils/MeshUtils.h"
#include "utils/channel.h"


namespace curaengine::communication::arcus
{

using namespace types;
using namespace types::geometry;

ArcusCommunication::ArcusCommunication()
    : path_compiler(std::make_unique<PathCompiler>())
{
}

ArcusCommunication::~ArcusCommunication()
{
    spdlog::info("Closing connection.");
    if (socket_)
    {
        socket_->close();
    }
}

bool ArcusCommunication::connect(const std::string& ip, const uint16_t port)
{
    socket_ = std::make_unique<Arcus::Socket>();
    socket_->addListener(new Listener);

    socket_->registerMessageType(&proto::Slice::default_instance());
    socket_->registerMessageType(&proto::MeshGroup::default_instance());
    socket_->registerMessageType(&proto::Object::default_instance());
    socket_->registerMessageType(&proto::StartSlice::default_instance());
    socket_->registerMessageType(&proto::Layer::default_instance());
    socket_->registerMessageType(&proto::LayerOptimized::default_instance());
    socket_->registerMessageType(&proto::Progress::default_instance());
    socket_->registerMessageType(&proto::GCodeLayer::default_instance());
    socket_->registerMessageType(&proto::SliceUUID::default_instance());
    socket_->registerMessageType(&proto::PrintTimeMaterialEstimates::default_instance());
    socket_->registerMessageType(&proto::InitialExtruder::default_instance());
    socket_->registerMessageType(&proto::SlicingFinished::default_instance());

    spdlog::info("Connecting to {}:{}", ip, port);
    socket_->connect(ip, port);

    constexpr std::chrono::milliseconds time_until_next_try{ 100 };
    Arcus::SocketState socket_state = socket_->getState();
    while (socket_state != Arcus::SocketState::Connected && socket_state != Arcus::SocketState::Error)
    {
        std::this_thread::sleep_for(time_until_next_try); // Wait until we're connected. Check every XXXms.
        socket_state = socket_->getState();
    }

    if (socket_state != Arcus::SocketState::Connected)
    {
        return false;
    }

    spdlog::info("Connected to {}:{}", ip, port);
    return true;
}

// On the one hand, don't expose the socket for normal use, but on the other, we need to mock it for unit-tests.
void ArcusCommunication::setSocketMock(Arcus::Socket* socket)
{
    socket_.reset(socket);
}

template<class Message>
void ArcusCommunication::sendMessage(Message&& message) const
{
    // The content of the message is moved, not copied
    socket_->sendMessage(std::make_shared<std::remove_cvref_t<Message>>(std::move(message)));
}

void ArcusCommunication::sendGCodePart(const std::string& gcode_part)
{
    std::string message_str = plugins::slots::instance().modify<plugins::v0::SlotID::POSTPROCESS_MODIFY>(gcode_part);
    if (message_str.empty())
    {
        return;
    }

    proto::GCodeLayer message;
    message.set_data(std::move(message_str));
    sendMessage(std::move(message));
}

std::shared_ptr<Slice> ArcusCommunication::makeSlice(const proto::Slice& slice_message)
{
    auto slice = std::make_shared<Slice>();

#ifdef SENTRY_URL
    sentry_value_t user = sentry_value_new_object();
    sentry_value_set_by_key(user, "id", sentry_value_new_string(slice_message.sentry_id().c_str()));
    if (slice_message.has_user_name())
    {
        sentry_value_set_by_key(user, "username", sentry_value_new_string(slice_message.user_name().c_str()));
    }
    sentry_set_user(user);
    sentry_set_tag("cura.version", slice_message.cura_version().c_str());
    if (slice_message.has_project_name())
    {
        sentry_set_tag("cura.project_name", slice_message.project_name().c_str());
    }
#endif

#ifdef ENABLE_PLUGINS
    for (const auto& plugin : slice_message.engine_plugins())
    {
        const auto slot_id = static_cast<plugins::v0::SlotID>(plugin.id());
        plugins::slots::instance().connect(slot_id, plugin.plugin_name(), plugin.plugin_version(), utils::createChannel({ plugin.address(), plugin.port() }));
#ifdef SENTRY_URL
        sentry_set_tag(fmt::format("plugin_{}.version", plugin.plugin_name()).c_str(), plugin.plugin_version().c_str());
#endif
    }
#endif // ENABLE_PLUGINS

    readGlobalSettingsMessage(slice_message.global_settings(), slice->scene.settings);
    readExtruderSettingsMessage(slice_message.extruders(), slice->scene);

    const size_t extruder_count = slice->scene.extruders.size();

    // For each setting, register what extruder it should be obtained from (if this is limited to an extruder).
    for (const proto::SettingExtruder& setting_extruder : slice_message.limit_to_extruder())
    {
        const int32_t extruder_nr = setting_extruder.extruder(); // Cast from proto::int to int32_t!
        if (extruder_nr < 0 || extruder_nr >= static_cast<int32_t>(extruder_count))
        {
            // If it's -1 it should be ignored as per the spec. Let's also ignore it if it's beyond range.
            continue;
        }
        ExtruderTrain& extruder = slice->scene.extruders[setting_extruder.extruder()];
        slice->scene.limit_to_extruder.emplace(setting_extruder.name(), &extruder);
    }

    return slice;
}

bool ArcusCommunication::hasSlice()
{
    current_slice_.reset();

    if (slice_count_ >= 1) // Only slice once per run of CuraEngine. See documentation of slice_count_.
    {
        return false;
    }

    while (true)
    {
        // Blocks until a message is received, returns a null message when the socket has been closed
        const Arcus::MessagePtr message = socket_->takeNextMessage();
        if (! message)
        {
            return false;
        }

        if (const auto* slice_message = dynamic_cast<const proto::Slice*>(message.get()))
        {
            spdlog::debug("Received a Slice message.");
            current_slice_ = makeSlice(*slice_message);
        }
        else if (const auto* mesh_group_message = dynamic_cast<const proto::MeshGroup*>(message.get()))
        {
            if (! current_slice_)
            {
                spdlog::error("Received mesh group message without a current slice.");
                return false;
            }

            readMeshGroupMessage(*mesh_group_message, current_slice_->scene);
        }
        else if (const auto* object_message = dynamic_cast<const proto::Object*>(message.get()))
        {
            if (! current_slice_)
            {
                spdlog::error("Received object message without a current slice.");
                return false;
            }

            if (current_slice_->scene.getMeshGroups().empty())
            {
                spdlog::error("Received object message without a mesh group.");
                return false;
            }

            readObjectMessage(*object_message, current_slice_->scene.extruders, *current_slice_->scene.getMeshGroups().back());
        }
        else if (dynamic_cast<const proto::StartSlice*>(message.get()))
        {
            spdlog::debug("Received a StartSlice message.");
            return current_slice_ != nullptr;
        }
        else
        {
            spdlog::warn("Received an unexpected message of type {}", message->GetTypeName());
        }
    }
}

void ArcusCommunication::sendCurrentPosition(const Point3LL& position)
{
    path_compiler->setCurrentPosition(position);
}

void ArcusCommunication::sendSliceUUID(const std::string& slice_uuid) const
{
    proto::SliceUUID message;
    message.set_slice_uuid(slice_uuid);
    sendMessage(std::move(message));
}

void ArcusCommunication::sendFinishedSlicing() const
{
    sendMessage(proto::SlicingFinished());
}

void ArcusCommunication::sendLayerComplete(const LayerIndex::value_type& layer_nr, const coord_t& z, const coord_t& thickness)
{
    proto::LayerOptimized* layer = path_compiler->getOptimizedLayerById(layer_nr);
    layer->set_height(z);
    layer->set_thickness(thickness);
}

void ArcusCommunication::sendLineTo(
    const PrintFeatureType& type,
    const Point3LL& to,
    const coord_t& line_width,
    const coord_t& line_thickness,
    const Velocity& velocity,
    const PrintSegmentAttributes& print_attributes)
{
    path_compiler->sendLineTo(type, to, line_width, line_thickness, velocity, print_attributes);
}

void ArcusCommunication::sendOptimizedLayerData()
{
    path_compiler->flushPathSegments(); // Make sure the last path segment has been flushed from the compiler.

    SliceDataStruct<proto::LayerOptimized>& data = path_compiler->getOptimizedLayers();
    data.sliced_objects++;
    data.current_layer_offset = data.current_layer_count;
    if (data.sliced_objects < Application::getInstance().current_slice_->scene.getMeshGroups().size()) // Nothing to send.
    {
        return;
    }
    spdlog::info("Sending {} layers.", data.current_layer_count);

    for (auto& entry : data.slice_data) // Note: This is in no particular order!
    {
        sendMessage(std::move(entry.second)); // Send the actual layers.
    }

    data.sliced_objects = 0;
    data.current_layer_count = 0;
    data.current_layer_offset = 0;
    data.slice_data.clear();
}

void ArcusCommunication::sendPrintInformation(const std::vector<Duration>& time_estimates, const PrintInformation& print_information) const
{
    proto::PrintTimeMaterialEstimates message;

    message.set_time_infill(time_estimates[static_cast<unsigned char>(PrintFeatureType::Infill)]);
    message.set_time_inset_0(time_estimates[static_cast<unsigned char>(PrintFeatureType::OuterWall)]);
    message.set_time_inset_x(time_estimates[static_cast<unsigned char>(PrintFeatureType::InnerWall)]);
    message.set_time_none(time_estimates[static_cast<unsigned char>(PrintFeatureType::NoneType)]);
    message.set_time_retract(time_estimates[static_cast<unsigned char>(PrintFeatureType::StationaryRetractUnretract)]);
    message.set_time_skin(time_estimates[static_cast<unsigned char>(PrintFeatureType::Skin)]);
    message.set_time_skirt(time_estimates[static_cast<unsigned char>(PrintFeatureType::SkirtBrim)]);
    message.set_time_support(time_estimates[static_cast<unsigned char>(PrintFeatureType::Support)]);
    message.set_time_support_infill(time_estimates[static_cast<unsigned char>(PrintFeatureType::SupportInfill)]);
    message.set_time_support_interface(time_estimates[static_cast<unsigned char>(PrintFeatureType::SupportInterface)]);
    message.set_time_prime_tower(time_estimates[static_cast<unsigned char>(PrintFeatureType::PrimeTower)]);
    message.set_time_travel(
        time_estimates[static_cast<unsigned char>(PrintFeatureType::MoveUnretracted)] + time_estimates[static_cast<unsigned char>(PrintFeatureType::MoveRetracted)]
        + time_estimates[static_cast<unsigned char>(PrintFeatureType::MoveWhileRetracting)] + time_estimates[static_cast<unsigned char>(PrintFeatureType::MoveWhileUnretracting)]);

    for (size_t extruder_nr = 0; extruder_nr < Application::getInstance().current_slice_->scene.extruders.size(); extruder_nr++)
    {
        proto::MaterialEstimates* material_message = message.add_materialestimates();
        material_message->set_id(extruder_nr);

        const std::optional<ExtruderPrintInformation>& extruder_info = print_information.extruders_info[extruder_nr];
        if (extruder_info.has_value())
        {
            material_message->set_material_amount(extruder_info->filament_amount);
            material_message->set_material_length(extruder_info->filament_length);
            material_message->set_material_weight(extruder_info->filament_weight);
            material_message->set_material_cost(extruder_info->filament_cost);
            material_message->set_material_name(extruder_info->material_name);
        }
        else
        {
            material_message->set_material_amount(std::numeric_limits<float>::signaling_NaN());
            // NOTE: Set to signalling-NaN to specify that no calculations should be done on the result, and if attempted, should fail fast instead of propagate.
            //       Instead, it's meant to repressent the state of a completely unused extruder or tool, since a value of 0.0 could be a rounding error.
            //       (Also future-proof: '0.0' might conceivably signal a state in which a tool is used that doesn't extrude material, 'NaN' still means unused.)
            material_message->set_material_length(0.0);
            material_message->set_material_weight(0.0);
            material_message->set_material_cost(0.0);
            material_message->set_material_name("");
        }
    }

    sendMessage(std::move(message));

    proto::InitialExtruder initial_extruder_message;
    initial_extruder_message.set_extruder_nr(print_information.initial_extruder_nr.value_or(0));
    sendMessage(std::move(initial_extruder_message));
}

void ArcusCommunication::sendProgress(double progress) const
{
    const int rounded_amount = 1000 * progress;
    if (last_sent_progress == rounded_amount) // No need to send another tiny update step.
    {
        return;
    }

    const size_t mesh_groups_count = Application::getInstance().current_slice_->scene.getMeshGroups().size();
    proto::Progress message;
    double progress_all_objects = progress / mesh_groups_count;
    progress_all_objects += path_compiler->getOptimizedLayers().sliced_objects * (1.0 / mesh_groups_count);
    message.set_amount(progress_all_objects);
    sendMessage(std::move(message));

    const_cast<ArcusCommunication*>(this)->last_sent_progress = rounded_amount;
}

void ArcusCommunication::setLayerForSend(const LayerIndex::value_type& layer_nr)
{
    path_compiler->setLayer(layer_nr);
}

void ArcusCommunication::setExtruderForSend(const ExtruderTrain& extruder)
{
    path_compiler->setExtruder(extruder);
}

void ArcusCommunication::sliceNext()
{
    if (! current_slice_)
    {
        spdlog::error("Cannot slice, no current slice available.");
        return;
    }

    if (current_slice_->scene.getMeshGroups().empty())
    {
        spdlog::error("Cannot slice, scene has no mesh groups.");
        return;
    }

    plugins::slots::instance().broadcast<plugins::v0::SlotID::SETTINGS_BROADCAST>(current_slice_->scene);
    Application::getInstance().current_slice_ = current_slice_;

    spdlog::info("Start actual slicing.");

    current_slice_->compute();
    sendFinishedSlicing();
    current_slice_.reset();
    slice_count_++;
}


void ArcusCommunication::readGlobalSettingsMessage(const proto::SettingList& global_settings_message, Settings& settings)
{
    for (const proto::Setting& setting_message : global_settings_message.settings())
    {
        settings.add(setting_message.name(), setting_message.value());
    }
}

void ArcusCommunication::readExtruderSettingsMessage(const google::protobuf::RepeatedPtrField<proto::Extruder>& extruder_messages, Scene& scene)
{
    // Make sure we have enough extruders added currently.
    const size_t extruder_count = scene.settings.get<size_t>("machine_extruder_count");
    for (size_t extruder_nr = 0; extruder_nr < extruder_count; extruder_nr++)
    {
        scene.extruders.emplace_back(extruder_nr, &scene.settings);
    }

    // Parse the extruder number and the settings from the messages.
    for (const proto::Extruder& extruder_message : extruder_messages)
    {
        const int32_t extruder_nr = extruder_message.id(); // Cast from proto::int to int32_t!
        if (extruder_nr < 0 || extruder_nr >= static_cast<int32_t>(extruder_count))
        {
            spdlog::warn("Received extruder index that is out of range: {}", extruder_nr);
            continue;
        }
        ExtruderTrain& extruder
            = scene.extruders[extruder_nr]; // Extruder messages may arrive out of order, so don't iteratively get the next extruder but take the extruder_nr from this message.
        for (const proto::Setting& setting_message : extruder_message.settings().settings())
        {
            extruder.settings_.add(setting_message.name(), setting_message.value());
        }
    }
}

void ArcusCommunication::readMeshGroupMessage(const proto::MeshGroup& mesh_group_message, Scene& scene)
{
    auto mesh_group = std::make_shared<MeshGroup>();

    // Load the settings in the mesh group.
    for (const proto::Setting& setting : mesh_group_message.settings())
    {
        mesh_group->settings.add(setting.name(), setting.value());
    }

    scene.appendMeshGroup(mesh_group);
}

void ArcusCommunication::readObjectMessage(const proto::Object& object_message, const std::vector<ExtruderTrain>& extruders, MeshGroup& mesh_group)
{
    Matrix4x3D matrix;
    constexpr size_t bytes_per_face = sizeof(Point3F) * 3; // 3 vectors per face.
    constexpr size_t bytes_per_uv = sizeof(Point2F) * 3; // 3 vectors per face.
    const size_t face_count = object_message.vertices().size() / bytes_per_face;

    if (face_count <= 0)
    {
        spdlog::warn("Got an empty mesh. Ignoring it!");
        return;
    }

    Mesh& mesh = mesh_group.meshes.emplace_back();

    // Load the settings for the mesh.
    for (const proto::Setting& setting : object_message.settings())
    {
        mesh.settings_.add(setting.name(), setting.value());
    }

    // Set the parent setting to the correct extruder.
    const auto extruder_nr = mesh.settings_.get<size_t>("extruder_nr");
    const ExtruderTrain& extruder = extruders[extruder_nr];
    mesh.settings_.setParent(&extruder.settings_);

    mesh.reserveFaces(face_count);
    mesh.reserveVertices(face_count / 2 + 1); // The vertices are melded, so in a closed mesh there are roughly half as many of them as faces

    // Read the vertices and UV coordinates directly from the message data, which avoids any intermediate copy
    const bool has_uv_coordinates = object_message.uv_coordinates().size() >= face_count * bytes_per_uv;

    for (size_t face = 0; face < face_count; face++)
    {
        const Point3F* float_vertices = reinterpret_cast<const Point3F*>(object_message.vertices().data() + face * bytes_per_face);
        const std::array<Point3LL, 3> vertices{ matrix.apply(float_vertices[0].toPoint3d()),
                                                matrix.apply(float_vertices[1].toPoint3d()),
                                                matrix.apply(float_vertices[2].toPoint3d()) };

        if (has_uv_coordinates)
        {
            const Point2F* uv_coordinates = reinterpret_cast<const Point2F*>(object_message.uv_coordinates().data() + face * bytes_per_uv);
            mesh.addFace(vertices[0], vertices[1], vertices[2], uv_coordinates[0], uv_coordinates[1], uv_coordinates[2]);
        }
        else
        {
            mesh.addFace(vertices[0], vertices[1], vertices[2]);
        }
    }

    utils::loadTextureFromString(object_message.texture(), mesh);

    mesh.mesh_name_ = object_message.name();
    mesh.finish();
}

} // namespace curaengine::communication::arcus
