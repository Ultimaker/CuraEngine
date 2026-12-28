// Copyright (c) 2026 UltiMaker
// CuraEngine is released under the terms of the AGPLv3 or higher.

#pragma once
#ifdef ARCUS

#include <memory>
#include <unordered_map>

#include "types/LayerIndex.h"

namespace curaengine::communication
{

/*!
 * \brief A template structure used to store data to be sent to the front end.
 */
template<typename T>
class SliceDataStruct
{
    // You are not allowed to copy this data, so no copy constructor or assignment operator.
    SliceDataStruct(const SliceDataStruct&) = delete;
    SliceDataStruct& operator=(const SliceDataStruct&) = delete;

public:
    SliceDataStruct() = default;

    size_t sliced_objects{ 0 }; //!< The number of sliced objects for this sliced object list.

    std::unordered_map<types::LayerIndex::value_type, int> current_layer_ids; //!< Local layer numbers to preview IDs for the current object.
    std::unordered_map<int, std::shared_ptr<T>> slice_data;
};

} // namespace curaengine::communication

#endif // ARCUS
