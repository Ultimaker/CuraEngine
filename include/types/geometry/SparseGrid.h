// Copyright (c) 2026 UltiMaker
// Copyright (c) 2026 Scott Lenser
// CuraEngine is released under the terms of the AGPLv3 or higher.

#pragma once

#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <iterator>
#include <limits>
#include <utility>
#include <vector>

#include "types/geometry/Point2LL.h"
#include "types/geometry/SquareGrid.h"

namespace curaengine::types::geometry
{

/*! \brief Sparse grid which can locate spatially nearby elements efficiently.
 *
 * \note This is an abstract template class which doesn't have any functions to insert elements.
 * \see SparsePointGrid
 *
 * \tparam ElemT The element type to store.
 */
template<class ElemT>
class SparseGrid : public SquareGrid
{
public:
    using Elem = ElemT;

    using GridPoint = SquareGrid::GridPoint;
    using grid_coord_t = SquareGrid::grid_coord_t;

    /*! \brief Flat intrusive-chain multimap from GridPoint to ElemT.
     *
     * Stores entries contiguously in a vector with uint32_t bucket chains, eliminating
     * per-element heap allocations and reducing memory footprint compared to std::unordered_multimap.
     */
    class FlatGridMap
    {
    public:
        using value_type = std::pair<GridPoint, Elem>;
        static constexpr uint32_t empty_index = std::numeric_limits<uint32_t>::max();

        struct Entry
        {
            value_type kv;
            uint32_t next;

            template<typename... Args>
            Entry(const GridPoint& key, uint32_t next_idx, Args&&... args)
                : kv(std::piecewise_construct, std::forward_as_tuple(key), std::forward_as_tuple(std::forward<Args>(args)...))
                , next(next_idx)
            {
            }
        };

        class iterator
        {
        public:
            using iterator_category = std::random_access_iterator_tag;
            using value_type = FlatGridMap::value_type;
            using difference_type = std::ptrdiff_t;
            using pointer = value_type*;
            using reference = value_type&;

            iterator() = default;
            explicit iterator(Entry* ptr)
                : ptr_(ptr)
            {
            }

            reference operator*() const
            {
                return ptr_->kv;
            }
            pointer operator->() const
            {
                return &ptr_->kv;
            }
            iterator& operator++()
            {
                ++ptr_;
                return *this;
            }
            iterator operator++(int)
            {
                iterator tmp = *this;
                ++ptr_;
                return tmp;
            }
            iterator& operator--()
            {
                --ptr_;
                return *this;
            }
            iterator operator--(int)
            {
                iterator tmp = *this;
                --ptr_;
                return tmp;
            }
            iterator& operator+=(difference_type n)
            {
                ptr_ += n;
                return *this;
            }
            iterator& operator-=(difference_type n)
            {
                ptr_ -= n;
                return *this;
            }
            iterator operator+(difference_type n) const
            {
                return iterator(ptr_ + n);
            }
            iterator operator-(difference_type n) const
            {
                return iterator(ptr_ - n);
            }
            difference_type operator-(const iterator& other) const
            {
                return ptr_ - other.ptr_;
            }
            reference operator[](difference_type n) const
            {
                return ptr_[n].kv;
            }
            bool operator==(const iterator& other) const = default;
            auto operator<=>(const iterator& other) const = default;

        private:
            Entry* ptr_{ nullptr };
        };

        class const_iterator
        {
        public:
            using iterator_category = std::random_access_iterator_tag;
            using value_type = FlatGridMap::value_type;
            using difference_type = std::ptrdiff_t;
            using pointer = const value_type*;
            using reference = const value_type&;

            const_iterator() = default;
            explicit const_iterator(const Entry* ptr)
                : ptr_(ptr)
            {
            }

            reference operator*() const
            {
                return ptr_->kv;
            }
            pointer operator->() const
            {
                return &ptr_->kv;
            }
            const_iterator& operator++()
            {
                ++ptr_;
                return *this;
            }
            const_iterator operator++(int)
            {
                const_iterator tmp = *this;
                ++ptr_;
                return tmp;
            }
            const_iterator& operator--()
            {
                --ptr_;
                return *this;
            }
            const_iterator operator--(int)
            {
                const_iterator tmp = *this;
                --ptr_;
                return tmp;
            }
            const_iterator& operator+=(difference_type n)
            {
                ptr_ += n;
                return *this;
            }
            const_iterator& operator-=(difference_type n)
            {
                ptr_ -= n;
                return *this;
            }
            const_iterator operator+(difference_type n) const
            {
                return const_iterator(ptr_ + n);
            }
            const_iterator operator-(difference_type n) const
            {
                return const_iterator(ptr_ - n);
            }
            difference_type operator-(const const_iterator& other) const
            {
                return ptr_ - other.ptr_;
            }
            reference operator[](difference_type n) const
            {
                return ptr_[n].kv;
            }
            bool operator==(const const_iterator& other) const = default;
            auto operator<=>(const const_iterator& other) const = default;

        private:
            const Entry* ptr_{ nullptr };
        };

        void max_load_factor(double factor)
        {
            max_load_factor_ = std::max(0.25, factor);
            updateRehashThreshold();
        }

        void reserve(size_t elem_count)
        {
            if (elem_count == 0U)
            {
                return;
            }
            entries_.reserve(elem_count);
            const size_t desired_buckets = nextPow2(static_cast<size_t>(std::ceil(static_cast<double>(elem_count) / max_load_factor_)));
            if (desired_buckets > buckets_.size())
            {
                rehash(desired_buckets);
            }
        }

        bool empty() const
        {
            return entries_.empty();
        }

        size_t size() const
        {
            return entries_.size();
        }

        template<typename... Args>
        void emplace(const GridPoint& key, Args&&... args)
        {
            if (buckets_.empty())
            {
                rehash(16U);
            }
            else if (entries_.size() + 1U > max_entries_before_rehash_)
            {
                rehash(buckets_.size() * 2U);
            }
            assert(entries_.size() < empty_index);
            const size_t bucket = hashKey(key) & bucket_mask_;
            const uint32_t new_idx = static_cast<uint32_t>(entries_.size());
            entries_.emplace_back(key, buckets_[bucket], std::forward<Args>(args)...);
            buckets_[bucket] = new_idx;
        }

        template<typename Func>
        bool forEachInCell(const GridPoint& key, Func&& func) const
        {
            if (buckets_.empty())
            {
                return true;
            }
            for (uint32_t idx = buckets_[hashKey(key) & bucket_mask_]; idx != empty_index; idx = entries_[idx].next)
            {
                const Entry& entry = entries_[idx];
                if (entry.kv.first == key)
                {
                    if (! func(entry.kv.second))
                    {
                        return false;
                    }
                }
            }
            return true;
        }

        iterator begin()
        {
            return iterator(entries_.data());
        }
        iterator end()
        {
            return iterator(entries_.data() + entries_.size());
        }
        const_iterator begin() const
        {
            return const_iterator(entries_.data());
        }
        const_iterator end() const
        {
            return const_iterator(entries_.data() + entries_.size());
        }

    private:
        static size_t hashKey(const GridPoint& pt) noexcept
        {
            const uint64_t x = static_cast<uint64_t>(pt.X);
            const uint64_t y = static_cast<uint64_t>(pt.Y);
            uint64_t h = (x * 0x9e3779b97f4a7c15ULL) ^ (y * 0xbf58476d1ce4e5b9ULL);
            h ^= h >> 30;
            h *= 0xbf58476d1ce4e5b9ULL;
            h ^= h >> 27;
            return static_cast<size_t>(h);
        }

        static size_t nextPow2(size_t n) noexcept
        {
            size_t p = 8U;
            while (p < n)
            {
                p <<= 1U;
            }
            return p;
        }

        void updateRehashThreshold()
        {
            max_entries_before_rehash_ = static_cast<size_t>(std::floor(static_cast<double>(buckets_.size()) * max_load_factor_));
            if (max_entries_before_rehash_ == 0U && ! buckets_.empty())
            {
                max_entries_before_rehash_ = 1U;
            }
        }

        void rehash(size_t new_bucket_count)
        {
            buckets_.assign(new_bucket_count, empty_index);
            bucket_mask_ = new_bucket_count - 1U;
            updateRehashThreshold();
            for (uint32_t idx = 0U; idx < static_cast<uint32_t>(entries_.size()); ++idx)
            {
                const size_t bucket = hashKey(entries_[idx].kv.first) & bucket_mask_;
                entries_[idx].next = buckets_[bucket];
                buckets_[bucket] = idx;
            }
        }

        std::vector<Entry> entries_;
        std::vector<uint32_t> buckets_;
        size_t bucket_mask_{ 0U };
        size_t max_entries_before_rehash_{ 0U };
        double max_load_factor_{ 1.0 };
    };

    using GridMap = FlatGridMap;

    using iterator = typename GridMap::iterator;
    using const_iterator = typename GridMap::const_iterator;

    /*! \brief Constructs a sparse grid with the specified cell size.
     *
     * \param[in] cell_size The size to use for a cell (square) in the grid.
     *    Typical values would be around 0.5-2x of expected query radius.
     * \param[in] elem_reserve Number of elements to research space for.
     * \param[in] max_load_factor Maximum average load factor before rehashing.
     */
    SparseGrid(coord_t cell_size, size_t elem_reserve = 0U, double max_load_factor = 1.0);

    iterator begin()
    {
        return grid_.begin();
    }

    iterator end()
    {
        return grid_.end();
    }

    const_iterator begin() const
    {
        return grid_.begin();
    }

    const_iterator end() const
    {
        return grid_.end();
    }

    /*! \brief Returns all data within radius of query_pt.
     *
     * Finds all elements with location within radius of \p query_pt.  May
     * return additional elements that are beyond radius.
     *
     * Average running time is a*(1 + 2 * radius / cell_size)**2 +
     * b*cnt where a and b are proportionality constance and cnt is
     * the number of returned items.  The search will return items in
     * an area of (2*radius + cell_size)**2 on average.  The max range
     * of an item from the query_point is radius + cell_size.
     *
     * \param[in] query_pt The point to search around.
     * \param[in] radius The search radius.
     * \return Vector of elements found
     */
    std::vector<Elem> getNearby(const types::geometry::Point2LL& query_pt, coord_t radius) const;

    static const std::function<bool(const Elem&)> no_precondition;

    /*!
     * Find the nearest element to a given \p query_pt within \p radius.
     *
     * \param[in] query_pt The point for which to find the nearest object.
     * \param[in] radius The search radius.
     * \param[out] elem_nearest the nearest element. Only valid if function returns true.
     * \param[in] precondition A precondition which must return true for an element
     *    to be considered for output
     * \return True if and only if an object has been found within the radius.
     */
    bool
        getNearest(const types::geometry::Point2LL& query_pt, coord_t radius, Elem& elem_nearest, const std::function<bool(const Elem& elem)> precondition = no_precondition) const;

    /*! \brief Process elements from cells that might contain sought after points.
     *
     * Processes elements from cell that might have elements within \p
     * radius of \p query_pt.  Processes all elements that are within
     * radius of query_pt.  May process elements that are up to radius +
     * cell_size from query_pt.
     *
     * \param[in] query_pt The point to search around.
     * \param[in] radius The search radius.
     * \param[in] process_func Processes each element.  process_func(elem) is
     *    called for each element in the cell. Processing stops if function returns false.
     * \return Whether we need to continue processing after this function
     */
    template<typename Func>
    bool processNearby(const types::geometry::Point2LL& query_pt, coord_t radius, Func&& process_func) const;

    /*! \brief Process elements from cells that might contain sought after points along a line.
     *
     * Processes elements from cells that cross the line \p query_line.
     * May process elements that are up to sqrt(2) * cell_size from \p query_line.
     *
     * \param[in] query_line The line along which to check each cell
     * \param[in] process_func Processes each element.  process_func(elem) is
     *    called for each element in the cells. Processing stops if function returns false.
     * \return Whether we need to continue processing after this function
     */
    template<typename Func>
    bool processLine(const std::pair<types::geometry::Point2LL, types::geometry::Point2LL>& query_line, Func&& process_elem_func) const;

protected:
    /*! \brief Process elements from the cell indicated by \p grid_pt.
     *
     * \param[in] grid_pt The grid coordinates of the cell.
     * \param[in] process_func Processes each element.  process_func(elem) is
     *    called for each element in the cell. Processing stops if function returns false.
     * \return Whether we need to continue processing a next cell.
     */
    template<typename Func>
    bool processFromCell(const GridPoint& grid_pt, Func&& process_func) const;

    /*! \brief Map from grid locations (GridPoint) to elements (Elem). */
    GridMap grid_;
};


template<class ElemT>
SparseGrid<ElemT>::SparseGrid(coord_t cell_size, size_t elem_reserve, double max_load_factor)
    : SquareGrid(cell_size)
{
    // Must be before the reserve call.
    grid_.max_load_factor(max_load_factor);
    if (elem_reserve != 0U)
    {
        grid_.reserve(elem_reserve);
    }
}

template<class ElemT>
template<typename Func>
bool SparseGrid<ElemT>::processFromCell(const GridPoint& grid_pt, Func&& process_func) const
{
    return grid_.forEachInCell(grid_pt, process_func);
}

template<class ElemT>
template<typename Func>
bool SparseGrid<ElemT>::processNearby(const types::geometry::Point2LL& query_pt, coord_t radius, Func&& process_func) const
{
    if (grid_.empty())
    {
        return true;
    }
    return SquareGrid::processNearbyTemplate(
        query_pt,
        radius,
        [&process_func, this](const GridPoint& grid_pt)
        {
            return processFromCell(grid_pt, process_func);
        });
}

template<class ElemT>
template<typename Func>
bool SparseGrid<ElemT>::processLine(const std::pair<types::geometry::Point2LL, types::geometry::Point2LL>& query_line, Func&& process_elem_func) const
{
    if (grid_.empty())
    {
        return true;
    }
    return SquareGrid::processLineCellsTemplate(
        query_line,
        [&process_elem_func, this](const GridPoint& grid_loc)
        {
            return processFromCell(grid_loc, process_elem_func);
        });
}

template<class ElemT>
std::vector<typename SparseGrid<ElemT>::Elem> SparseGrid<ElemT>::getNearby(const types::geometry::Point2LL& query_pt, coord_t radius) const
{
    std::vector<Elem> ret;
    processNearby(
        query_pt,
        radius,
        [&ret](const Elem& elem)
        {
            ret.push_back(elem);
            return true;
        });
    return ret;
}

template<class ElemT>
const std::function<bool(const typename SparseGrid<ElemT>::Elem&)> SparseGrid<ElemT>::no_precondition = [](const typename SparseGrid<ElemT>::Elem&)
{
    return true;
};

template<class ElemT>
bool SparseGrid<ElemT>::getNearest(const types::geometry::Point2LL& query_pt, coord_t radius, Elem& elem_nearest, const std::function<bool(const Elem& elem)> precondition) const
{
    bool found = false;
    int64_t best_dist2 = static_cast<int64_t>(radius) * radius;
    processNearby(
        query_pt,
        radius,
        [&query_pt, &elem_nearest, &found, &best_dist2, &precondition](const Elem& elem)
        {
            if (! precondition(elem))
            {
                return true;
            }
            int64_t dist2 = types::geometry::vSize2(elem.point - query_pt);
            if (dist2 < best_dist2)
            {
                found = true;
                elem_nearest = elem;
                best_dist2 = dist2;
            }
            return true;
        });
    return found;
}

} // namespace curaengine::types::geometry
