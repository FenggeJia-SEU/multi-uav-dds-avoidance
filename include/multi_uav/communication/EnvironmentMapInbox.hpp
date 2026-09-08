#pragma once

#include <map>
#include <set>
#include <tuple>
#include <vector>

#include "multi_uav/core/EnvironmentMap.hpp"

namespace multi_uav
{
namespace communication
{

/** Shared revision/deduplication rules for Mock and native DDS receivers. */
class EnvironmentMapInbox
{
public:
    bool enqueue(const core::EnvironmentMapFeature& feature)
    {
        if (!core::validEnvironmentMapFeature(feature))
        {
            return false;
        }

        const MapKey map_key(feature.source_id, feature.map_id);
        RevisionState& state = revisions_[map_key];
        if (feature.revision < state.revision)
        {
            return false;
        }
        if (feature.revision > state.revision)
        {
            state.revision = feature.revision;
            state.feature_count = feature.feature_count;
            state.timestamp_ms = feature.timestamp_ms;
            state.feature_ids.clear();
            for (auto item = pending_.begin(); item != pending_.end();)
            {
                if (std::get<0>(item->first) == feature.source_id &&
                    std::get<1>(item->first) == feature.map_id)
                {
                    item = pending_.erase(item);
                }
                else
                {
                    ++item;
                }
            }
        }
        else if (feature.feature_count != state.feature_count ||
                 feature.timestamp_ms != state.timestamp_ms)
        {
            return false;
        }

        if (!state.feature_ids.insert(feature.feature_id).second)
        {
            return false;
        }

        pending_[FeatureKey(feature.source_id, feature.map_id, feature.feature_id)] = feature;
        return true;
    }

    std::vector<core::EnvironmentMapFeature> take()
    {
        std::vector<core::EnvironmentMapFeature> result;
        result.reserve(pending_.size());
        for (const auto& item : pending_)
        {
            result.push_back(item.second);
        }
        pending_.clear();
        return result;
    }

    void reset()
    {
        revisions_.clear();
        pending_.clear();
    }

private:
    using MapKey = std::pair<core::UavId, std::uint32_t>;
    using FeatureKey = std::tuple<core::UavId, std::uint32_t, std::uint32_t>;

    struct RevisionState
    {
        std::uint32_t revision = 0;
        std::uint32_t feature_count = 0;
        core::TimestampMs timestamp_ms = 0;
        std::set<std::uint32_t> feature_ids;
    };

    std::map<MapKey, RevisionState> revisions_;
    std::map<FeatureKey, core::EnvironmentMapFeature> pending_;
};

} // namespace communication
} // namespace multi_uav
