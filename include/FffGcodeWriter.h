// Copyright (c) 2026 UltiMaker
// CuraEngine is released under the terms of the AGPLv3 or higher

#pragma once

#include <condition_variable>
#include <memory>
#include <mutex>
#include <optional>
#include <unordered_map>
#include <vector>

#include "ExtruderUse.h"
#include "FanSpeedLayerTimeSettings.h"
#include "GCodePathConfig.h"
#include "LayerPlan.h"
#include "LayerPlanBuffer.h"
#include "LinesOrderingMethod.h"
#include "PrintInformation.h"
#include "gcode/GCodeExport.h"
#include "types/EFillMethod.h"
#include "types/LayerVector.h"
#include "types/NoCopy.h"
#include "types/TimeKeeper.h"

namespace curaengine::types
{
class AngleDegrees;
struct MeshPathConfigs;
} // namespace curaengine::types

namespace curaengine::types::geometry
{
class Shape;
}

namespace curaengine
{


class SkinPart;
class SliceDataStorage;
class SliceMeshStorage;
class SliceLayer;
class SliceLayerPart;

class InsetOrderOptimizer;

/*!
 * Secondary stage in Fused Filament Fabrication processing: The generated polygons are used in the gcode generation.
 * Some polygons in the SliceDataStorage signify areas which are to be filled with parallel lines,
 * while other polygons signify the contours which should be printed.
 *
 * The main function of this class is FffGcodeWriter::writeGCode().
 */
class FffGcodeWriter : public types::NoCopy
{
    friend class FffProcessor; // Because FffProcessor exposes finalize (TODO)
    friend class DISABLED_FffGcodeWriterTest_SurfaceGetsExtraInfillLinesUnderIt_Test;

private:
    types::coord_t max_object_height; //!< The maximal height of all previously sliced meshgroups, used to avoid collision when moving to the next meshgroup to print.

    /*
     * Buffer for all layer plans (of type LayerPlan)
     *
     * The layer plans are buffered so that we can start heating up a nozzle several layers before it needs to be used.
     * Another reason is to perform Auto Temperature.
     */
    LayerPlanBuffer layer_plan_buffer;

    /*!
     * Per-layer handoff store for generated infill lines so layer N can read layer N-1's
     * infill lines as soon as layer N-1 finishes generating infill for that mesh, without
     * blocking on the strictly sequential LayerPlanBuffer consumer.
     */
    class CompletedInfillLinesStore
    {
    public:
        void reset(size_t total_layers);
        void clear();
        bool isActive() const
        {
            return ! slots_.empty();
        }
        void publishMesh(types::LayerIndex layer_nr, const SliceMeshStorage* mesh, types::geometry::MixedLinesSet infill_lines);
        void markLayerComplete(types::LayerIndex layer_nr);
        types::geometry::MixedLinesSet waitAndGet(types::LayerIndex layer_nr, const SliceMeshStorage* mesh) const;
        void release(types::LayerIndex layer_nr);

    private:
        struct Slot
        {
            mutable std::mutex mutex;
            mutable std::condition_variable cv;
            bool layer_complete = false;
            std::unordered_map<const SliceMeshStorage*, types::geometry::MixedLinesSet> mesh_infill_lines;
        };
        std::vector<std::unique_ptr<Slot>> slots_;
    };

    mutable CompletedInfillLinesStore completed_infill_lines_;

    /*!
     * The class holding the current state of the gcode being written.
     *
     * It holds information such as the last written position etc.
     */
    gcode::GCodeExport gcode;

    //!< For each layer, the extruders to be used in that layer in the order in which they are going to be used
    types::LayerVector<std::vector<ExtruderUse>> extruder_order_per_layer;

    std::vector<std::vector<size_t>> mesh_order_per_extruder; //!< For each extruder, the order of the meshes (first element is first mesh to be printed)

    /*!
     * For each extruder on which layer the prime will be planned,
     * or a large negative number if it's already planned outside of \ref FffGcodeWriter::processLayer
     *
     * Depending on whether we need to prime on the first layer, or anywhere in the print,
     * the layer numbers are all zero (or less in case of raft)
     * or they are the first layer at which the extruder is needed
     */
    types::LayerIndex extruder_prime_layer_nr[max_extruders];

    std::vector<FanSpeedLayerTimeSettings> fan_speed_layer_time_settings_per_extruder; //!< The settings used relating to minimal layer time
                                                                                       //!< and fan speeds. Configured for each extruder.

    std::string slice_uuid; //!< The UUID of the current slice.

    PrintInformation print_info_; //!< Global print information calculated along slicing

public:
    /*
     * \brief Construct a g-code writer.
     *
     * This sets the initial state of the printer correctly in itself, so that
     * it's ready for writing.
     */
    FffGcodeWriter();

    /*!
     * Write all the gcode for the current meshgroup.
     * This is the primary function of this class.
     *
     * \param[in] storage The data storage from which to get the polygons to print and the areas to fill.
     * \param timeKeeper The stop watch to see how long it takes for each of the stages in the slicing process.
     */
    void writeGCode(SliceDataStorage& storage, types::TimeKeeper& timeKeeper);

private:
    struct ProcessLayerResult
    {
        LayerPlan* layer_plan;
        types::TimeKeeper time_keeper;
    };

    struct RoofingFlooringSettingsNames
    {
        std::string extruder_nr;
        std::string pattern_0; // Infill pattern on layer 0
        std::string pattern_x; // Infill pattern on layers others than 0
        std::string monotonic;
    };

    /*! Helper structure to pre-process then later add the optimized insets */
    struct InsetsPreprocessResult
    {
        std::shared_ptr<InsetOrderOptimizer> walls_optimizer{}; // Contains the ready-to-add optimized insets
        bool spiralize{ false }; // Indicates whether this layer is a regular or a spiral layer
    };

    static const RoofingFlooringSettingsNames roofing_settings_names;
    static const RoofingFlooringSettingsNames flooring_settings_names;
    static const RoofingFlooringSettingsNames skin_settings_names;

    /*!
     * \brief Set the FffGcodeWriter::fan_speed_layer_time_settings by
     * retrieving all settings from the global/per-meshgroup settings.
     */
    void setConfigFanSpeedLayerTime();

    /*!
     * Set the retraction and wipe config globally, per extruder and per mesh.
     *
     * \param[out] storage The data storage to which to save the configurations
     */
    void setConfigRetractionAndWipe(SliceDataStorage& storage);

    /*!
     * Get the extruder with which to start the print.
     *
     * Generally this is the extruder of the adhesion type in use, but in case
     * the platform adhesion type is none, the support extruder is used. If
     * support is also disabled, the extruder with lowest number which is used
     * on the first layer is used as initial extruder.
     *
     * \param[in] storage where to get settings from.
     */
    size_t getStartExtruder(const SliceDataStorage& storage) const;

    /*!
     * Set the infill angles and skin angles in the SliceDataStorage.
     *
     * These lists of angles are cycled through to get the infill angle of a specific layer.
     *
     * \param mesh The mesh for which to determine the infill and skin angles.
     */
    void setInfillAndSkinAngles(SliceMeshStorage& mesh);

    /*!
     * Set the support and interface infill angles in the SliceDataStorage.
     *
     * Default angles depend on which pattern it's using and in certain patterns it
     * alternates between layers.
     *
     * These lists of angles are cycled through to get the support infill angle of a specific layer.
     *
     * \param storage The storage for which to determine the support infill angles.
     */
    void setSupportAngles(SliceDataStorage& storage);

    /*!
     * Move up and over the already printed meshgroups to print the next meshgroup.
     *
     * \param[in] storage where the slice data is stored.
     */
    void processNextMeshGroupCode(const SliceDataStorage& storage);

    /*!
     * Add raft layer plans onto the FffGcodeWriter::layer_plan_buffer
     *
     * \param[in,out] storage where the slice data is stored.
     */
    void processRaft(const SliceDataStorage& storage);

    void startRaftLayer(const SliceDataStorage& storage, LayerPlan& gcode_layer, const types::LayerIndex layer_nr, size_t layer_extruder, size_t& current_extruder);

    void endRaftLayer(const SliceDataStorage& storage, LayerPlan& gcode_layer, const types::LayerIndex layer_nr, size_t& current_extruder, const bool append_to_prime_tower = true);

    /*!
     * Convert the polygon data of a layer into a layer plan on the FffGcodeWriter::layer_plan_buffer
     *
     * In case of negative layer numbers, create layers only containing the data from
     * the helper parts (support etc) to fill up the gap between the raft and the model.
     *
     * \param[in] storage where the slice data is stored.
     * \param layer_nr The index of the layer to write the gcode of.
     * \param total_layers The total number of layers.
     * \return The layer plans
     */
    ProcessLayerResult processLayer(const SliceDataStorage& storage, types::LayerIndex layer_nr, const size_t total_layers) const;

    /*!
     * This function checks whether prime blob should happen for any extruder on the first layer.
     * Priming will always happen, but the actual priming may or may not include a prime blob.
     *
     * Technically, this function checks whether any extruder needs to be primed (with a prime blob)
     * separately just before they are used.
     *
     * \return whether any extruder need to be primed separately just before they are used
     */
    bool getExtruderNeedPrimeBlobDuringFirstLayer(const SliceDataStorage& storage, const size_t extruder_nr) const;

    /*!
     * Add the skirt or the brim to the layer plan \p gcodeLayer if it hasn't already been added yet.
     *
     * This function should be called for only one layer;
     * calling it for multiple layers results in the skirt/brim being printed on multiple layers.
     *
     * \param storage where the slice data is stored.
     * \param gcode_layer The initial planning of the g-code of the layer.
     * \param extruder_nr The extruder train for which to process the skirt or
     * brim.
     * \param layer_nr The index of the layer to write the gcode of.
     */
    void processSkirtBrim(const SliceDataStorage& storage, LayerPlan& gcode_layer, const unsigned int extruder_nr, const types::LayerIndex layer_nr) const;

    /*!
     * Add the support brim to the layer plan
     *
     * \param storage where the slice data is stored.
     * \param gcode_layer The initial planning of the g-code of the layer.
     * \param extruder_nr The extruder train for which to process the brim.
     * \param layer_nr The index of the layer to write the gcode of.
     */
    static void processSupportBrim(const SliceDataStorage& storage, LayerPlan& gcode_layer, const unsigned int extruder_nr, const types::LayerIndex layer_nr);

    /*!
     * Adds the ooze shield to the layer plan \p gcodeLayer.
     *
     * \param[in] storage where the slice data is stored.
     * \param gcodeLayer The initial planning of the gcode of the layer.
     */
    void processOozeShield(const SliceDataStorage& storage, LayerPlan& gcodeLayer) const;

    /*!
     * Adds the draft protection screen to the layer plan \p gcodeLayer.
     *
     * \param[in] storage where the slice data is stored.
     * \param gcodeLayer The initial planning of the gcode of the layer.
     */
    void processDraftShield(const SliceDataStorage& storage, LayerPlan& gcodeLayer) const;

    /*!
     * Calculate in which order to plan the extruders for each layer
     * Store the order of extruders for each layer in extruder_order_per_layer for normal layers
     * and the order of extruders for raft/filler layers in extruder_order_per_layer_negative_layers.
     *
     * Only extruders which are (most probably) going to be used are planned
     *
     * \note At the planning stage we only have information on areas, not how those are filled.
     * If an area is too small to be filled with anything it will still get specified as being used with the extruder for that area.
     *
     * Computes \ref FffGcodeWriter::extruder_order_per_layer and \ref FffGcodeWriter::extruder_order_per_layer_negative_layers
     *
     * \param[in] storage where the slice data is stored.
     */
    void calculateExtruderOrderPerLayer(const SliceDataStorage& storage);

    /*!
     * Calculate on which layer we should be priming for each extruder.
     *
     * The extruders are primed on the lowest layer at which they are used.
     * \param storage Slice data storage containing information on which layers
     * each extruder is used.
     */
    void calculatePrimeLayerPerExtruder(const SliceDataStorage& storage);

    /*!
     * Gets a list of extruders that are used on the given layer.
     * When it's on the first layer, the prime blob will also be taken into account.
     *
     * \note At the planning stage we only have information on areas, not how those are filled.
     * If an area is too small to be filled with anything it will still get specified as being used with the extruder for that area.
     *
     * \param[in] storage where the slice data is stored.
     * \param current_extruder The current extruder with which we last printed
     * \param global_extruders_used The extruders that are at some point used for the print job
     * \return The order of extruders for a layer beginning with \p current_extruder
     */
    std::vector<ExtruderUse>
        getUsedExtrudersOnLayer(const SliceDataStorage& storage, const size_t start_extruder, const types::LayerIndex& layer_nr, const std::vector<bool>& global_extruders_used)
            const;

    /*!
     * Calculate in which order to plan the meshes of a specific extruder
     * Each mesh which has some feature printed with the extruder is included in this order.
     * One mesh can occur in the mesh order of multiple extruders.
     *
     * \param[in] storage where the slice data is stored.
     * \param extruder_nr The extruder for which to determine the order
     * \return A vector of mesh indices ordered on print order for that extruder.
     */
    std::vector<size_t> calculateMeshOrder(const SliceDataStorage& storage, const size_t extruder_nr) const;

    /*!
     * Add a single layer from a single mesh-volume to the layer plan \p gcodeLayer in mesh surface mode.
     *
     * \param mesh The mesh to add to the layer plan \p gcodeLayer.
     * \param mesh_config the line config with which to print a print feature
     * \param gcodeLayer The initial planning of the gcode of the layer.
     */
    void addMeshLayerToGCode_meshSurfaceMode(const SliceMeshStorage& mesh, const types::MeshPathConfigs& mesh_config, LayerPlan& gcodeLayer) const;

    /*!
     * Add the open polylines from a single layer from a single mesh-volume to the layer plan \p gcodeLayer for mesh the surface modes.
     *
     * \param[in] storage where the slice data is stored.
     * \param mesh The mesh for which to add to the layer plan \p gcodeLayer.
     * \param mesh_config the line config with which to print a print feature
     * \param gcodeLayer The initial planning of the gcode of the layer.
     */
    void addMeshOpenPolyLinesToGCode(const SliceMeshStorage& mesh, const types::MeshPathConfigs& mesh_config, LayerPlan& gcode_layer) const;

    /*!
     * Add all features of a given extruder from a single layer from a single mesh-volume to the layer plan \p gcode_layer.
     *
     * This adds all features (e.g. walls, skin etc.) of this \p mesh to the gcode which are printed using \p extruder_nr
     *
     * \param[in] storage where the slice data is stored.
     * \param mesh The mesh to add to the layer plan \p gcode_layer.
     * \param extruder_nr The extruder for which to print all features of the mesh which should be printed with this extruder
     * \param mesh_config the line config with which to print a print feature
     * \param gcode_layer The initial planning of the gcode of the layer.
     */
    void addMeshLayerToGCode(
        const SliceDataStorage& storage,
        const SliceMeshStorage& mesh,
        const size_t extruder_nr,
        const types::MeshPathConfigs& mesh_config,
        LayerPlan& gcode_layer,
        bool is_last_occurrence_of_extruder = true) const;

    /*!
     * Add all features of the given extruder from a single part from a given layer of a mesh-volume to the layer plan \p gcode_layer.
     * This only adds the features which are printed with \p extruder_nr.
     *
     * \param[in] storage where the slice data is stored.
     * \param storage Storage to get global settings from.
     * \param mesh The mesh to add to the layer plan \p gcode_layer.
     * \param extruder_nr The extruder for which to print all features of the mesh which should be printed with this extruder
     * \param mesh_config the line config with which to print a print feature
     * \param part The part to add
     * \param gcode_layer The initial planning of the gcode of the layer.
     */
    void addMeshPartToGCode(
        const SliceDataStorage& storage,
        const SliceMeshStorage& mesh,
        const size_t extruder_nr,
        const types::MeshPathConfigs& mesh_config,
        const SliceLayerPart& part,
        LayerPlan& gcode_layer,
        bool publish_infill_after = false) const;

    /*!
     * \brief Add infill for a given part in a layer plan.
     *
     * \param gcodeLayer The initial planning of the gcode of the layer.
     * \param mesh The mesh for which to add to the layer plan \p gcodeLayer.
     * \param extruder_nr The extruder for which to print all features of the
     * mesh which should be printed with this extruder.
     * \param mesh_config the line config with which to print a print feature.
     * \param part The part for which to create gcode.
     * \param near_end_location The location where the infill should preferably end close to
     * \return Whether this function added anything to the layer plan.
     */
    bool processInfill(
        const SliceDataStorage& storage,
        LayerPlan& gcodeLayer,
        const SliceMeshStorage& mesh,
        const size_t extruder_nr,
        const types::MeshPathConfigs& mesh_config,
        const SliceLayerPart& part,
        const std::optional<types::geometry::Point2LL>& near_end_location = std::nullopt) const;

    /*!
     * \brief Add thicker (multiple layers) sparse infill for a given part in a
     * layer plan.
     *
     * \param gcodeLayer The initial planning of the gcode of the layer.
     * \param mesh The mesh for which to add to the layer plan \p gcodeLayer.
     * \param extruder_nr The extruder for which to print all features of the
     * mesh which should be printed with this extruder.
     * \param mesh_config The line config with which to print a print feature.
     * \param part The part for which to create gcode.
     * \param start_move_inwards_length The length of the extra inwards moves to be added at the start of each infill line
     * \param end_move_inwards_length The length of the extra inwards moves to be added at the end of each infill line
     * \param near_end_location The location where the infill should preferably end close to
     * \param split_near_end_location If true, the infill open polyline that passes closer to the near_end_location will be split to provide a proper start/end position
     * \return Whether this function added anything to the layer plan.
     */
    bool processMultiLayerInfill(
        LayerPlan& gcodeLayer,
        const SliceMeshStorage& mesh,
        const size_t extruder_nr,
        const types::MeshPathConfigs& mesh_config,
        const SliceLayerPart& part,
        const types::coord_t start_move_inwards_length = 0,
        const types::coord_t end_move_inwards_length = 0,
        const std::optional<types::geometry::Point2LL>& near_end_location = std::nullopt,
        const bool split_near_end_location = false) const;

    /*!
     * \brief Add normal sparse infill for a given part in a layer.
     * \param gcodeLayer The initial planning of the gcode of the layer.
     * \param mesh The mesh for which to add to the layer plan \p gcodeLayer.
     * \param extruder_nr The extruder for which to print all features of the
     * mesh which should be printed with this extruder
     * \param mesh_config The line config with which to print a print feature.
     * \param part The part for which to create gcode.
     * \param start_move_inwards_length The length of the extra inwards moves to be added at the start of each infill line
     * \param end_move_inwards_length The length of the extra inwards moves to be added at the end of each infill line
     * \param near_end_location The location where the infill should preferably end close to
     * \param split_near_end_location If true, the infill open polyline that passes closer to the near_end_location will be split to provide a proper start/end position
     * \return Whether this function added anything to the layer plan.
     */
    bool processSingleLayerInfill(
        const SliceDataStorage& storage,
        LayerPlan& gcodeLayer,
        const SliceMeshStorage& mesh,
        const size_t extruder_nr,
        const types::MeshPathConfigs& mesh_config,
        const SliceLayerPart& part,
        const types::coord_t start_move_inwards_length = 0,
        const types::coord_t end_move_inwards_length = 0,
        const std::optional<types::geometry::Point2LL>& near_end_location = std::nullopt,
        const bool split_near_end_location = false) const;

    /*!
     * Generate the insets for the walls of a given layer part, without inserting them to the layer plan
     * \param[in] storage where the slice data is stored.
     * \param gcodeLayer The initial planning of the gcode of the layer.
     * \param mesh The mesh for which to add to the layer plan \p gcodeLayer.
     * \param extruder_nr The extruder for which to print all features of the mesh which should be printed with this extruder
     * \param mesh_config The extruder for which to print all features of the mesh which should be printed with this extruder
     * \param part The part for which to create gcode
     * \param end_infill_close_to_seam Indicates whether the infill will end close to the seam, in which case we can slightly adjust the insets ordering
     * \return The content to be later inserted
     */
    std::optional<InsetsPreprocessResult> preProcessInsets(
        const SliceDataStorage& storage,
        LayerPlan& gcodeLayer,
        const SliceMeshStorage& mesh,
        const size_t extruder_nr,
        const types::MeshPathConfigs& mesh_config,
        const SliceLayerPart& part,
        const bool end_infill_close_to_seam) const;

    OverrideAreas
        makeLayerMasks(const SliceDataStorage& storage, LayerPlan& gcode_layer, const SliceMeshStorage& mesh, const types::MeshPathConfigs& mesh_config, const SliceLayerPart& part)
            const;

    /*!
     * Inserts the previously processed insets
     * @param preprocess_result The pre-processed insets to be added
     * @param storage storage where the slice data is stored.
     * @param gcode_layer The initial planning of the gcode of the layer.
     * @param mesh The mesh for which to add to the layer plan \p gcodeLayer.
     * @param extruder_nr The extruder for which to print all features of the mesh which should be printed with this extruder
     * @param mesh_config The extruder for which to print all features of the mesh which should be printed with this extruder
     * @param part The part for which to create gcode
     * @param infill_added Indicates whether infill was added just before
     * @return Whether this function added anything to the layer plan
     */
    bool endProcessInsets(
        InsetsPreprocessResult& preprocess_result,
        const OverrideAreas overhang_areas,
        const SliceDataStorage& storage,
        LayerPlan& gcode_layer,
        const SliceMeshStorage& mesh,
        const size_t extruder_nr,
        const types::MeshPathConfigs& mesh_config,
        const SliceLayerPart& part,
        const bool infill_added) const;

    /*!
     * Generate the a spiralized wall for a given layer part.
     * \param[in] storage where the slice data is stored.
     * \param[out] gcodeLayer The initial planning of the gcode of the layer.
     * \param mesh_config the line config with which to print a print feature
     * \param part The part for which to create gcode
     * \param mesh The mesh for which to add to the layer plan \p gcodeLayer.
     */
    void processSpiralizedWall(
        const SliceDataStorage& storage,
        LayerPlan& gcode_layer,
        const types::MeshPathConfigs& mesh_config,
        const SliceLayerPart& part,
        const SliceMeshStorage& mesh) const;

    /*!
     * Add the gcode of the top/bottom skin of the given part and of the perimeter gaps.
     *
     * \param[in] storage where the slice data is stored.
     * \param gcode_layer The initial planning of the gcode of the layer.
     * \param mesh The mesh for which to add to the layer plan \p gcode_layer.
     * \param extruder_nr The extruder for which to print all features of the mesh which should be printed with this extruder
     * \param mesh_config the line config with which to print a print feature
     * \param part The part for which to create gcode
     * \return Whether this function added anything to the layer plan
     */
    bool processSkin(
        const SliceDataStorage& storage,
        LayerPlan& gcode_layer,
        const SliceMeshStorage& mesh,
        const size_t extruder_nr,
        const types::MeshPathConfigs& mesh_config,
        const SliceLayerPart& part) const;

    /*!
     * Add the gcode of the top/bottom skin of the given skin part and of the perimeter gaps.
     *
     * Perimeter gaps are handled for the current extruder for the following features if they are printed with this extruder.
     * - skin outlines
     * - roofing (if concentric)
     * - top/bottom (if concentric)
     * They are all printed at the end of printing the skin part features which are printed with this extruder.
     *
     * Note that the normal perimeter gaps are printed with the outer wall extruder,
     * while newly generated perimeter gaps
     * are printed with the extruder with which the feature was printed which generated the gaps.
     *
     * \param[in] storage where the slice data is stored.
     * \param gcode_layer The initial planning of the gcode of the layer.
     * \param mesh The mesh for which to add to the layer plan \p gcode_layer.
     * \param extruder_nr The extruder for which to print all features of the mesh which should be printed with this extruder
     * \param mesh_config the line config with which to print a print feature
     * \param skin_part The skin part for which to create gcode
     * \return Whether this function added anything to the layer plan
     */
    bool processSkinPart(
        const SliceDataStorage& storage,
        LayerPlan& gcode_layer,
        const SliceMeshStorage& mesh,
        const size_t extruder_nr,
        const types::MeshPathConfigs& mesh_config,
        const SkinPart& skin_part) const;

    /*!
     * Add the normal skinfill which is the area inside the innermost skin inset
     * which doesn't have air directly above it if we're printing roofing
     *
     * \param[in] storage where the slice data is stored.
     * \param gcode_layer The initial planning of the gcode of the layer.
     * \param mesh The mesh for which to add to the layer plan \p gcode_layer.
     * \param extruder_nr The extruder for which to print all features of the mesh which should be printed with this extruder
     * \param mesh_config the line config with which to print a print feature
     * \param skin_fill The shape of the skin for which to create gcode
     * \param[out] added_something Whether this function added anything to the layer plan
     */
    void processTopBottom(
        const SliceDataStorage& storage,
        LayerPlan& gcode_layer,
        const SliceMeshStorage& mesh,
        const size_t extruder_nr,
        const RoofingFlooringSettingsNames& settings_names,
        const types::MeshPathConfigs& mesh_config,
        const GCodePathConfig& default_config,
        const std::vector<types::AngleDegrees>& angles,
        const types::geometry::Shape& skin_fill,
        const bool is_roofing_flooring,
        bool& added_something) const;

    /*!
     * Process a dense skin feature like roofing or top/bottom
     *
     * \param[in] storage where the slice data is stored.
     * \param gcode_layer The initial planning of the gcode of the layer.
     * \param mesh The mesh for which to add to the layer plan \p gcode_layer.
     * \param extruder_nr The extruder for which to print all features of the mesh which should be printed with this extruder
     * \param area The area to fill
     * \param config the line config with which to print the print feature
     * \param pattern the pattern with which to fill the print feature
     * \param skin_angle the angle to use for linear infill types
     * \param skin_overlap The amount by which to expand the \p area
     * \param skin density Sets the density of the the skin lines by adjusting the distance between them (normal skin is 1.0)
     * \param monotonic Whether to order lines monotonically (``true``) or to
     * \param is_roofing_flooring Indicates whether we are currently processing a top/bottom layer, or a skin layer
     * minimise travel moves (``false``).
     * \param[out] added_something Whether this function added anything to the layer plan
     * \param fan_speed fan speed override for this skin area
     * \param forced_small_area_width A specific value to be used for small_area_width when generating the infill, or nullopt to use the normal value
     * \param print_attributes Print attributes to be set for this segment, e.g. overhanging or bridging
     */
    void processSkinPrintFeature(
        const SliceDataStorage& storage,
        LayerPlan& gcode_layer,
        const SliceMeshStorage& mesh,
        const size_t extruder_nr,
        const types::geometry::Shape& area,
        const GCodePathConfig& config,
        const GCodePathConfig* bridge_config,
        types::EFillMethod pattern,
        const types::AngleDegrees skin_angle,
        const types::coord_t skin_overlap,
        const types::Ratio skin_density,
        const LinesOrderingMethod ordering,
        const bool is_roofing_flooring,
        bool& added_something,
        double fan_speed = GCodePathConfig::fan_speed_default,
        std::optional<types::coord_t> forced_small_area_width = std::nullopt,
        const OverrideAreas& override_areas = {}) const;

    /*!
     *  see if we can avoid printing a lines or zig zag style skin part in multiple segments by moving to
     *  a start point that would increase the chance that the skin will be printed in a single segment.
     *  Obviously, if the skin part contains holes then it will have to be printed in multiple segments anyway but
     *  doing this may still produce fewer skin seams or move a seam that would be across the middle of the part
     *  to a less noticeable position
     *
     * So, instead of this \/         We get this \/
     *                +------+               +------+
     *                |2///#1|               |1/////|
     *                |///#//|               |//////|
     *                |//#///|               |//////|
     *                |/#////|               |//////|
     *                |#/////|               |//////|
     *                +------+               +------+
     *     1, 2 = start locations of skin segments
     *     # = seam
     *
     * \param filling_part The part which we are going to fill with a linear filling type
     * \param filling_angle The angle of the filling lines
     * \param last_position The position the print head is in before going to fill the part
     * \return The location near where to start filling the part
     */
    std::optional<types::geometry::Point2LL> getSeamAvoidingLocation(const types::geometry::Shape& filling_part, int filling_angle, types::geometry::Point2LL last_position) const;

    /*!
     * Add the g-code for ironing the top surface.
     *
     * This produces additional low-extrusion moves that cover the top surface,
     * in order to smooth the surface more.
     *
     * \param storage The slice data storage in the highly unlikely case that printing the ironing requires printing a brim just before it
     * \param mesh The settings storage to get the ironing settings and skin
     * angles from.
     * \param layer The layer to process the ironing for.
     * \param line_config The configuration of the lines to draw the ironing
     * with.
     * \param[out] gcode_layer The output layer to put the resulting paths in.
     * \return Whether this function added anything to the layer plan.
     */
    bool processIroning(const SliceDataStorage& storage, const SliceMeshStorage& mesh, const SliceLayer& part, const GCodePathConfig& line_config, LayerPlan& gcode_layer) const;

    /*!
     * Add the support to the layer plan \p gcodeLayer of the current layer for all support parts with the given \p extruder_nr.
     * \param[in] storage where the slice data is stored.
     * \param gcodeLayer The initial planning of the gcode of the layer.
     * \return whether any support was added to the layer plan
     */
    bool addSupportToGCode(const SliceDataStorage& storage, LayerPlan& gcodeLayer, const size_t extruder_nr) const;

    /*!
     * Add the support lines/walls to the layer plan \p gcodeLayer of the current layer.
     * \param[in] storage where the slice data is stored.
     * \param gcode_layer The initial planning of the gcode of the layer.
     * \return whether any support infill was added to the layer plan
     */
    bool processSupportInfill(const SliceDataStorage& storage, LayerPlan& gcode_layer) const;

    /*!
     * Add the support roofs to the layer plan \p gcodeLayer of the current
     * layer.
     *
     * \param[in] storage Where the slice data is stored.
     * \param[in] support_roof_outlines which polygons to generate roofs for.
     * \param[in] current_roof_config config to be used.
     * \param gcodeLayer The initial planning of the g-code of the layer.
     * \return Whether any support skin was added to the layer plan.
     */
    bool addSupportRoofsToGCode(
        const SliceDataStorage& storage,
        const types::geometry::Shape& support_roof_outlines,
        const GCodePathConfig& current_roof_config,
        LayerPlan& gcode_layer) const;

    /*!
     * Add the support bottoms to the layer plan \p gcodeLayer of the current
     * layer.
     *
     * \param[in] storage Where the slice data is stored.
     * \param gcodeLayer The initial planning of the g-code of the layer.
     * \return Whether any support skin was added to the layer plan.
     */
    bool addSupportBottomsToGCode(const SliceDataStorage& storage, LayerPlan& gcodeLayer) const;

    /*!
     * Change to a new extruder, and add the prime tower instructions if the new extruder is different from the last.
     *
     * On layer 0 this function adds the skirt for the nozzle it switches to, instead of the prime tower.
     *
     * \param[in] storage where the slice data is stored.
     * \param gcode_layer The initial planning of the gcode of the layer.
     * \param extruder_nr The extruder to switch to.
     * \param append_to_prime_tower Indicates whether we should actually prime the extruder on the prime tower (normal
     *                              case before actually using the extruder) or just do the basic priming (i.e. on first
     *                              layer before starting the print
     */
    void setExtruder_addPrime(const SliceDataStorage& storage, LayerPlan& gcode_layer, const size_t extruder_nr, const bool append_to_prime_tower = true) const;

    /*!
     * Add the prime tower gcode for the current layer.
     * \param[in] storage where the slice data is stored.
     * \param gcodeLayer The initial planning of the gcode of the layer.
     * \param prev_extruder The current extruder with which we last printed.
     */
    void addPrimeTower(const SliceDataStorage& storage, LayerPlan& gcodeLayer, const size_t prev_extruder) const;

    /*!
     * Add the end gcode and set all temperatures to zero.
     */
    void finalize();

    /*!
     * Calculate for each layer the index of the vertex that is considered to be the seam
     * \param storage where the slice data is stored.
     * \param total_layers The total number of layers
     */
    void findLayerSeamsForSpiralize(SliceDataStorage& storage, size_t total_layers);

    /*!
     * Calculate the index of the vertex that is considered to be the seam for the given layer
     * \param storage where the slice data is stored.
     * \param mesh the mesh containing the layer of interest
     * \param layer_nr layer number of the layer whose seam verted index is required
     * \param last_layer_nr layer number of the previous layer
     * \return layer seam vertex index
     */
    unsigned int findSpiralizedLayerSeamVertexIndex(const SliceDataStorage& storage, const SliceMeshStorage& mesh, const int layer_nr, const int last_layer_nr);

    /*!
     * Retrieve all skin relevant to skin support from the indicated layer w.r.t. the indicated part (on an adjacent layer).
     *
     * \param skin_combined [out] Return parameter.
     * \param mesh [in] Relevant mesh.
     * \param part [in] The part that we're currently checking.
     * \param skin_layer_nr [in] A layer that is adjacent to the part (so either above or below the layer of the part).
     */
    static void getCombinedSkinForSkinSupport(types::geometry::Shape& skin_combined, const SliceMeshStorage& mesh, const SliceLayerPart& part, int skin_layer_nr);

    /*!
     * Partition the Infill regions by the skin at N layers above.
     *
     * When skin edge support layers is set this function will check N layers above the infill layer to see if there is
     * skin above. If this skin needs to be supported by a wall it will return true else it returns false. The Infill
     * outline of the Sparse density layer is partitioned into two polygons, either below the skin regions or outside
     * of the skin region.
     *
     * \param infill_below_skin [out] Polygons with infill below the skin
     * \param infill_not_below_skin [out] Polygons with infill outside of skin regions above
     * \param infill_sandwiched [out] Polygons with infill that both has regions of skin both above _and_ below
     * \param gcode_layer The initial planning of the gcode of the layer
     * \param mesh the mesh containing the layer of interest
     * \param part \param part The part for which to create gcode
     * \param infill_line_width line width of the infill
     */
    static void partitionInfillBySkinAbove(
        types::geometry::Shape& infill_below_skin,
        types::geometry::Shape& infill_not_below_skin,
        types::geometry::Shape& infill_sandwiched,
        const LayerPlan& gcode_layer,
        const SliceMeshStorage& mesh,
        const SliceLayerPart& part,
        types::coord_t infill_line_width);

    /*!
     * Find the first or last extruder used at the given layer. This may loop to lower layers if
     * there is no extryder on the one that has been asked. If no extruder can be found at all, the
     * very first used extruder will be returned.
     *
     * \param storage where the slice data is stored
     * \param layer_nr The layer for which we want the extruder index
     * \param last Indicates whether we want to retrieve the last or the first extruder being used
     * \return The first or last exruder used at the given index
     */
    size_t findUsedExtruderIndex(const SliceDataStorage& storage, const types::LayerIndex& layer_nr, bool last) const;
};

} // namespace curaengine
