/******************************************************************************
 * Software License Agreement (BSD License)
 *
 * Copyright (C) 2022, Basler AG. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions are met:
 *   * Redistributions of source code must retain the above copyright notice,
 *     this list of conditions and the following disclaimer.
 *   * Redistributions in binary form must reproduce the above copyright
 *     notice, this list of conditions and the following disclaimer in the
 *     documentation and/or other materials provided with the distribution.
 *   * No contributors' name may be used to endorse or promote products derived from
 *     this software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
 * AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
 * IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
 * ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR CONTRIBUTORS BE
 * LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
 * CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
 * SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
 * INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
 * CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
 * ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 *****************************************************************************/

#include "internal/pylon_ros2_camera_impl.hpp"

#include <string>
#include <vector>

namespace pylon_ros2_camera
{

namespace
{
    static const rclcpp::Logger LOGGER = rclcpp::get_logger("basler.pylon.ros2.pylon_ros2_camera");

    // Read a device's live DeviceUserID by opening it. Some cameras (e.g. the
    // Stereo mini over GenTL) report a blank name at enumeration time and only
    // expose DeviceUserID once open. Returns an empty string if it cannot be read.
    std::string readLiveDeviceUserId(Pylon::CTlFactory& tl_factory, const Pylon::CDeviceInfo& device_info)
    {
        try
        {
            Pylon::CInstantCamera probe(tl_factory.CreateDevice(device_info));
            probe.Open();
            GenApi::CStringPtr user_id_node(probe.GetNodeMap().GetNode("DeviceUserID"));
            std::string live_id;
            if (user_id_node.IsValid() && GenApi::IsReadable(user_id_node))
                live_id = std::string(user_id_node->GetValue().c_str());
            probe.Close();
            return live_id;
        }
        catch (const GenICam::GenericException&)
        {
            return std::string();
        }
    }
}

enum PYLON_CAM_TYPE
{
    GIGE = 1,
    USB = 2,
    DART = 3,
    GIGE2 = 4,
    BLAZE = 5,
    STEREO_MINI = 6,
    STEREO_ACE = 7,
    UNKNOWN = -1,
};

PylonROS2Camera::PylonROS2Camera()
    : binary_exp_search_(nullptr)
    , device_user_id_("")
    , img_rows_(0)
    , img_cols_(0)
    , img_size_byte_(0)
    , grab_timeout_(-1.0)
    , is_ready_(false)
    , is_binary_exposure_search_running_(false)
    , max_brightness_tolerance_(2.5)
{}

bool PylonROS2Camera::getLastChunkCounters(int64_t& frame_counter, int64_t& trigger_input_counter) const
{
    if (!last_chunk_counters_valid_)
    {
        return false;
    }

    frame_counter = last_frame_counter_;
    trigger_input_counter = last_trigger_input_counter_;

    return true;
}

PYLON_CAM_TYPE detectPylonCamType(const Pylon::CDeviceInfo& device_info)
{
    Pylon::String_t device_class;

    if (device_info.IsDeviceClassAvailable())
    {
        device_class = device_info.GetDeviceClass();
        
        if (device_class == "BaslerGigE")
        {
            if (device_info.IsModelNameAvailable())
            {
                std::string model_name(device_info.GetModelName());

                if (model_name.compare(0, 3, "acA") == 0)
                {
                    return GIGE;
                }
                else if (model_name.compare(0, 3, "a2A") == 0)
                {
                    return GIGE2;
                } 
                else 
                {
                    RCLCPP_ERROR_STREAM(LOGGER, "Found 'BaslerGigE' camera device type, "
                        << "but it is neither a ace, nor a ace2 camera device. "
                        << "Other camera types are not supported by this driver for now!");

                    return UNKNOWN;
                }
            }
        }
        else if (device_class == "BaslerUsb")
        {
            if (device_info.IsModelNameAvailable())
            {
                std::string model_name(device_info.GetModelName());

                if ( model_name.compare(0, 3, "acA") == 0 )
                {
                    return USB;
                }
                else if (model_name.compare(0, 3, "a2A") == 0)
                {
                    return USB;
                }
                else if (model_name.compare(0, 3, "daA") == 0)
                {
                    return DART;
                }
                else
                {
                    RCLCPP_ERROR_STREAM(LOGGER, "Found 'BaslerUsb' camera device type, "
                        << "but it is neither a Dart, nor a USB camera device. "
                        << "Other camera types are not supported by this driver for now!");
                    
                    return UNKNOWN;
                }
            }
            else
            {
                RCLCPP_ERROR_STREAM(LOGGER, "Error while detecting the pylon camera type from its Model Name. "
                    << "The connected camera has no Model Name available!");
                
                return UNKNOWN;
            }
        }
#ifdef HAVE_PYLON_BLAZE
        else if (device_class == "BaslerGTC/Basler/GenTL_Producer_for_Basler_blaze_101_cameras")
        {
            return BLAZE;
        }
#endif
#ifdef HAVE_PYLON_STEREO_MINI
        else if (device_class == "BaslerGTC/Basler/Stereo_mini")
        {
            return STEREO_MINI;
        }
#endif
#ifdef HAVE_PYLON_STEREO_ACE
        else if (device_class == "BaslerGTC/Basler/basler_xw")
        {
            return STEREO_ACE;
        }
#endif
        else
        {
            RCLCPP_ERROR_STREAM(LOGGER, "The detected camera type is: " << device_class << ". "
                << "This camera type is not supported by this driver.");

            return UNKNOWN;
        }
    }
    else
    {
        RCLCPP_ERROR_STREAM(LOGGER, "Error while detecting the pylon camera type from "
                << "its DeviceClass: Camera has no DeviceClass available!");

        return UNKNOWN;
    }

    return UNKNOWN;
}

std::unique_ptr<PylonROS2Camera> createFromDevice(PYLON_CAM_TYPE cam_type, Pylon::IPylonDevice* device)
{
    switch (cam_type)
    {
        case GIGE:
            return std::make_unique<PylonROS2GigECamera>(device);
        case GIGE2 :
            return std::make_unique<PylonROS2GigEAce2Camera>(device);
        case USB:
            return std::make_unique<PylonROS2USBCamera>(device);
        case DART:
            return std::make_unique<PylonROS2DARTCamera>(device);
#ifdef HAVE_PYLON_BLAZE
        case BLAZE:
            return std::make_unique<PylonROS2BlazeCamera>(device);
#endif
#ifdef HAVE_PYLON_STEREO_MINI
        case STEREO_MINI:
            return std::make_unique<PylonROS2StereoMiniCamera>(device);
#endif
#ifdef HAVE_PYLON_STEREO_ACE
        case STEREO_ACE:
            return std::make_unique<PylonROS2StereoAceCamera>(device);
#endif
        case UNKNOWN:
        default:
            return nullptr;
    }
}

std::unique_ptr<PylonROS2Camera> PylonROS2Camera::create(const std::string& device_user_id_to_open)
{
    try
    {
        // Before using any pylon methods, the pylon runtime must be initialized.
        Pylon::PylonInitialize();
        Pylon::CTlFactory& tl_factory = Pylon::CTlFactory::GetInstance();

        Pylon::DeviceInfoList_t device_list;
        
        // EnumerateDevices() returns the number of devices found
        if (0 == tl_factory.EnumerateDevices(device_list))
        {
            Pylon::PylonTerminate();
            RCLCPP_ERROR_ONCE(LOGGER, "No available camera device");
            return nullptr;
        }
        else
        {
            Pylon::DeviceInfoList_t::const_iterator it;
            if (device_user_id_to_open.empty())
            {
                for (it = device_list.begin(); it != device_list.end(); ++it)
                {
                    // The enumeration-time name is blank on some cameras (e.g. the
                    // Stereo mini), which only report their DeviceUserID once open;
                    // read the live value so the log and the stored id are correct.
                    std::string user_id(it->GetUserDefinedName().c_str());
                    if (user_id.empty())
                        user_id = readLiveDeviceUserId(tl_factory, *it);

                    RCLCPP_INFO_STREAM(LOGGER, "Found camera device!"
                                            << " Device Model: " << it->GetModelName()
                                            << " with Device User Id: " << user_id);

                    PYLON_CAM_TYPE cam_type = detectPylonCamType(*it);
                    if (cam_type != UNKNOWN)
                    {
                        std::unique_ptr<PylonROS2Camera> new_cam_ptr = createFromDevice(cam_type, tl_factory.CreateDevice(*it));
                        new_cam_ptr->device_user_id_ = user_id;
                        
                        return new_cam_ptr;
                    }
                }

                Pylon::PylonTerminate();
                RCLCPP_ERROR_ONCE(LOGGER, "No available compatible camera device");
                
                return nullptr;
            }

            // Match the requested id against a candidate user id: exact, or the
            // requested id being the tail of the candidate.
            auto id_matches = [&device_user_id_to_open](const std::string& candidate) -> bool
            {
                return (0 == device_user_id_to_open.compare(candidate)) ||
                       (device_user_id_to_open.length() < candidate.length() &&
                        0 == candidate.compare(candidate.length() - device_user_id_to_open.length(),
                                               device_user_id_to_open.length(),
                                               device_user_id_to_open));
            };

            bool found_desired_device = false;
            for ( it = device_list.begin(); it != device_list.end(); ++it )
            {
                if (id_matches(std::string(it->GetUserDefinedName())))
                {
                    found_desired_device = true;
                    break;
                }
            }

            // Some device classes (e.g. Basler Stereo mini over GenTL) leave the
            // enumeration-time user id blank and only report DeviceUserID once the
            // device is open. Open those and match on the live value.
            if (!found_desired_device)
            {
                for ( it = device_list.begin(); it != device_list.end(); ++it )
                {
                    if (!std::string(it->GetUserDefinedName()).empty())
                        continue;

                    std::string live_user_id;
                    try
                    {
                        Pylon::CInstantCamera probe(tl_factory.CreateDevice(*it));
                        probe.Open();
                        GenApi::CStringPtr user_id_node(probe.GetNodeMap().GetNode("DeviceUserID"));
                        if (user_id_node.IsValid() && GenApi::IsReadable(user_id_node))
                            live_user_id = std::string(user_id_node->GetValue().c_str());
                        probe.Close();
                    }
                    catch (const GenICam::GenericException& e)
                    {
                        RCLCPP_DEBUG_STREAM(LOGGER, "Could not read DeviceUserID from device "
                            << it->GetModelName() << ": " << e.GetDescription());
                        continue;
                    }

                    if (id_matches(live_user_id))
                    {
                        found_desired_device = true;
                        break;
                    }
                }
            }

            if (found_desired_device)
            {
                RCLCPP_INFO_STREAM(LOGGER, "Found camera device!"
                                            << " Device Model: " << it->GetModelName()
                                            << " with Device User Id: " << device_user_id_to_open);

                PYLON_CAM_TYPE cam_type = detectPylonCamType(*it);
                return createFromDevice(cam_type, tl_factory.CreateDevice(*it));
            }
            else
            {
                RCLCPP_ERROR_STREAM(LOGGER, "Couldn't find the camera that matches the "
                    << "specified Device User ID: " << device_user_id_to_open << "! "
                    << "Either the ID is wrong or the camera device is not connected (yet)");

                Pylon::PylonTerminate();
                return nullptr;
            }
        }
    }
    catch (GenICam::GenericException &e)
    {
        RCLCPP_ERROR_STREAM(LOGGER, "An exception occurred while opening the specified camera device "
            << "with Device User ID: " << device_user_id_to_open << ": \r\n"
            << e.GetDescription());

        Pylon::PylonTerminate();
        return nullptr;
    }
}

const std::string& PylonROS2Camera::deviceUserID() const
{
    return device_user_id_;
}

const size_t& PylonROS2Camera::imageRows() const
{
    return img_rows_;
}

const size_t& PylonROS2Camera::imageCols() const
{
    return img_cols_;
}

const size_t& PylonROS2Camera::imageSize() const
{
    return img_size_byte_;
}

const float& PylonROS2Camera::maxBrightnessTolerance() const
{
    return max_brightness_tolerance_;
}

const bool& PylonROS2Camera::isReady() const
{
    return is_ready_;
}

std::size_t PylonROS2Camera::numUserOutputs() const
{
    return user_output_selector_enums_.size();
}

const std::vector<float>& PylonROS2Camera::sequencerExposureTimes() const
{
    return seq_exp_times_;
}

const bool& PylonROS2Camera::isBinaryExposureSearchRunning() const
{
    return is_binary_exposure_search_running_;
}

PylonROS2Camera::~PylonROS2Camera()
{
    // Releases all Pylon resources.
    Pylon::PylonTerminate();
    if (binary_exp_search_)
    {
        delete binary_exp_search_;
        binary_exp_search_ = nullptr;
    }
}

}  // namespace pylon_ros2_camera
