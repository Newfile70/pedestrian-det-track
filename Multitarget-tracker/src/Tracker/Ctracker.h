#pragma once

#include <vector>
#include <memory>

#include "../common/defines.h"
#include "trajectory.h"
#include "TrackerSettings.h"

///
/// \brief The CTracker class
///
class BaseTracker
{
public:
    BaseTracker() = default;
    BaseTracker(const BaseTracker&) = delete;
    BaseTracker(BaseTracker&&) = delete;
    BaseTracker& operator=(const BaseTracker&) = delete;
    BaseTracker& operator=(BaseTracker&&) = delete;

    virtual ~BaseTracker(void) = default;

    virtual void Update(const regions_t& regions, cv::UMat currFrame, float fps) = 0;
    virtual void UpdateMat(const regions_t& regions, cv::Mat currFrame, float fps)
    {
        cv::UMat frame = currFrame.getUMat(cv::ACCESS_READ);
        Update(regions, frame, fps);
    }

    ///
    /// \brief Update tracker with point coordinates (convenience method for point tracking)
    /// \param points Vector of 2D points to track
    /// \param currFrame Current frame
    /// \param fps Frame rate
    /// \param objType Object type for all points (default: bad_type)
    /// \param confidence Confidence for all points (default: 1.0f)
    /// \param pointSize Size of minimal bounding box for each point (default: 1.0f)
    ///
    virtual void UpdateWithPoints(const points_t& points, cv::UMat currFrame, float fps, 
                                 objtype_t objType = bad_type, float confidence = 1.0f, float pointSize = 1.0f)
    {
        regions_t regions = PointsToRegions(points, objType, confidence, pointSize);
        Update(regions, currFrame, fps);
    }

    ///
    /// \brief Update tracker with point coordinates (Mat version)
    /// \param points Vector of 2D points to track
    /// \param currFrame Current frame
    /// \param fps Frame rate
    /// \param objType Object type for all points (default: bad_type)
    /// \param confidence Confidence for all points (default: 1.0f)
    /// \param pointSize Size of minimal bounding box for each point (default: 1.0f)
    ///
    virtual void UpdateWithPointsMat(const points_t& points, cv::Mat currFrame, float fps,
                                    objtype_t objType = bad_type, float confidence = 1.0f, float pointSize = 1.0f)
    {
        cv::UMat frame = currFrame.getUMat(cv::ACCESS_READ);
        UpdateWithPoints(points, frame, fps, objType, confidence, pointSize);
    }
    virtual bool CanGrayFrameToTrack() const = 0;
    virtual bool CanColorFrameToTrack() const = 0;
    virtual size_t GetTracksCount() const = 0;
    virtual void GetTracks(std::vector<TrackingObject>& tracks) const = 0;
    virtual std::vector<TrackingObject> GetTracksCopy() const
    {
        std::vector<TrackingObject> tracks;
        GetTracks(tracks);
        return tracks;
    }
    virtual void GetRemovedTracks(std::vector<track_id_t>& trackIDs) const = 0;

    ///
    /// \brief Get track centers as points (convenience method for point tracking)
    /// \param points Output vector of track center points
    /// \param trackIDs Output vector of corresponding track IDs (optional)
    ///
    virtual void GetTrackPoints(points_t& points, std::vector<track_id_t>* trackIDs = nullptr) const
    {
        std::vector<TrackingObject> tracks;
        GetTracks(tracks);
        
        points.clear();
        points.reserve(tracks.size());
        
        if (trackIDs)
        {
            trackIDs->clear();
            trackIDs->reserve(tracks.size());
        }
        
        for (const auto& track : tracks)
        {
            points.emplace_back(track.m_rrect.center);
            if (trackIDs)
                trackIDs->emplace_back(track.m_ID);
        }
    }

    ///
    /// \brief Get track centers as points with IDs (convenience method)
    /// \return Pair of points vector and track IDs vector
    ///
    virtual std::pair<points_t, std::vector<track_id_t>> GetTrackPointsWithIDs() const
    {
        points_t points;
        std::vector<track_id_t> trackIDs;
        GetTrackPoints(points, &trackIDs);
        return std::make_pair(points, trackIDs);
    }

    static std::unique_ptr<BaseTracker> CreateTracker(const TrackerSettings& settings);
};
