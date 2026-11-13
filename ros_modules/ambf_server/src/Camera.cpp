//==============================================================================
/*
    Software License Agreement (BSD License)
    Copyright (c) 2019-2024, AMBF
    (https://github.com/WPI-AIM/ambf)

    All rights reserved.

    Redistribution and use in source and binary forms, with or without
    modification, are permitted provided that the following conditions
    are met:

    * Redistributions of source code must retain the above copyright
    notice, this list of conditions and the following disclaimer.

    * Redistributions in binary form must reproduce the above
    copyright notice, this list of conditions and the following
    disclaimer in the documentation and/or other materials provided
    with the distribution.

    * Neither the name of authors nor the names of its contributors may
    be used to endorse or promote products derived from this software
    without specific prior written permission.

    THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
    "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
    LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
    FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
    COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
    INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
    BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
    LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
    CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
    LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
    ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
    POSSIBILITY OF SUCH DAMAGE.

    \author    <amunawar@wpi.edu>
    \author    Adnan Munawar
*/
//==============================================================================

#include "afLogger.h"
#include <ambf_server/Camera.h>

namespace ambf_comm{

const std::string projection_type_enum_to_str(ProjectionType enumVal)
{
    std::string enum_str = "";
    switch (enumVal) {
    case ProjectionType::PERSPECTIVE:
        enum_str = "PERSPECTIVE";
        break;
    case ProjectionType::ORTHOGRAPHIC:
        enum_str = "ORTHOGRAPHIC";
        break;
    default:
        break;
    }
    return enum_str;
}

const std::string view_mode_enum_to_str(ViewMode enumVal)
{
    std::string enum_str = "";
    switch (enumVal) {
    case ViewMode::MONO:
        enum_str = "MONO";
        break;
    case ViewMode::STEREO:
        enum_str = "STEREO";
        break;
    default:
        break;
    }
    return enum_str;
}

const std::string camera_param_enum_to_str(CameraParamsEnum enumVal)
{
    std::string enum_str = "";
    switch (enumVal) {
    case CameraParamsEnum::near_plane:
        enum_str = "near_plane";
        break;
    case CameraParamsEnum::far_plane:
        enum_str = "far_plane";
        break;
    case CameraParamsEnum::field_view_angle:
        enum_str = "field_view_angle";
        break;
    case CameraParamsEnum::orthographic_view_width:
        enum_str = "orthographic_view_width";
        break;
    case CameraParamsEnum::stereo_eye_separation:
        enum_str = "stereo_eye_separation";
        break;
    case CameraParamsEnum::stereo_focal_length:
        enum_str = "stereo_focal_length";
        break;
    case CameraParamsEnum::parent_name:
        enum_str = "parent_name";
        break;
    case CameraParamsEnum::projection:
        enum_str = "projection";
        break;
    case CameraParamsEnum::mode:
        enum_str = "mode";
        break;
    default:
        break;
    }

    return enum_str;
}

CameraParams::CameraParams(){
    m_paramsChanged = false;
    m_projection_type = ProjectionType::PERSPECTIVE;
    m_view_mode = ViewMode::MONO;
}

void Camera::set_params_on_server(){
    ambf_ral::set_parameter(m_nodePtr,
                            m_base_prefix + camera_param_enum_to_str(CameraParamsEnum::near_plane),
                            m_near_plane);
    ambf_ral::set_parameter(m_nodePtr,
                            m_base_prefix + camera_param_enum_to_str(CameraParamsEnum::far_plane),
                            m_far_plane);
    ambf_ral::set_parameter(m_nodePtr,
                            m_base_prefix + camera_param_enum_to_str(CameraParamsEnum::field_view_angle),
                            m_field_view_angle);
    ambf_ral::set_parameter(m_nodePtr,
                            m_base_prefix + camera_param_enum_to_str(CameraParamsEnum::orthographic_view_width),
                            m_orthographic_view_width);
    ambf_ral::set_parameter(m_nodePtr,
                            m_base_prefix + camera_param_enum_to_str(CameraParamsEnum::stereo_eye_separation),
                            m_stereo_eye_separation);
    ambf_ral::set_parameter(m_nodePtr,
                            m_base_prefix + camera_param_enum_to_str(CameraParamsEnum::stereo_focal_length),
                            m_stereo_focal_length);
    ambf_ral::set_parameter(m_nodePtr,
                            m_base_prefix + camera_param_enum_to_str(CameraParamsEnum::projection),
                            projection_type_enum_to_str(m_projection_type));
    ambf_ral::set_parameter(m_nodePtr,
                            m_base_prefix + camera_param_enum_to_str(CameraParamsEnum::mode),
                            view_mode_enum_to_str(m_view_mode));
    ambf_ral::set_parameter(m_nodePtr,
                            m_base_prefix + camera_param_enum_to_str(CameraParamsEnum::parent_name),
                            m_State.parent_name.data);
}

void Camera::update_params_from_server(){
    double np, fp, fva, ovw, ses, sfl;
    std::string pn;
    std::string pt, vm;
    ProjectionType pt_enum;
    ViewMode vm_enum;

    ambf_ral::get_parameter(m_nodePtr,
                            m_base_prefix + camera_param_enum_to_str(CameraParamsEnum::near_plane),
                            np);
    ambf_ral::get_parameter(m_nodePtr,
                            m_base_prefix + camera_param_enum_to_str(CameraParamsEnum::far_plane),
                            fp);
    ambf_ral::get_parameter(m_nodePtr,
                            m_base_prefix + camera_param_enum_to_str(CameraParamsEnum::field_view_angle),
                            fva);
    ambf_ral::get_parameter(m_nodePtr,
                            m_base_prefix + camera_param_enum_to_str(CameraParamsEnum::orthographic_view_width),
                            ovw);
    ambf_ral::get_parameter(m_nodePtr,
                            m_base_prefix + camera_param_enum_to_str(CameraParamsEnum::stereo_eye_separation),
                            ses);
    ambf_ral::get_parameter(m_nodePtr,
                            m_base_prefix + camera_param_enum_to_str(CameraParamsEnum::stereo_focal_length),
                            sfl);
    ambf_ral::get_parameter(m_nodePtr,
                            m_base_prefix + camera_param_enum_to_str(CameraParamsEnum::projection),
                            pt);
    ambf_ral::get_parameter(m_nodePtr,
                            m_base_prefix + camera_param_enum_to_str(CameraParamsEnum::mode),
                            vm);
    ambf_ral::get_parameter(m_nodePtr,
                            m_base_prefix + camera_param_enum_to_str(CameraParamsEnum::parent_name),
                            pn);

    if (pt.compare(projection_type_enum_to_str(ProjectionType::PERSPECTIVE)) == 0){
        pt_enum = ProjectionType::PERSPECTIVE;
    }
    else if (pt.compare(projection_type_enum_to_str(ProjectionType::ORTHOGRAPHIC)) == 0){
        pt_enum = ProjectionType::ORTHOGRAPHIC;
    }
    else{
        AF_ERROR("FOR CAMERA \"%s\" PROJECTION TYPE \"%s\" NOT UNDERSTOOD", m_name.c_str(), pt.c_str());
        AF_ERROR("VALID TYPES ARE: \n%s\n%s", projection_type_enum_to_str(ProjectionType::PERSPECTIVE).c_str(), projection_type_enum_to_str(ProjectionType::ORTHOGRAPHIC).c_str());
    }


    if (vm.compare(view_mode_enum_to_str(ViewMode::MONO)) == 0){
        vm_enum = ViewMode::MONO;
    }
    else if (vm.compare(view_mode_enum_to_str(ViewMode::STEREO)) == 0){
        vm_enum = ViewMode::STEREO;
    }
    else{
        AF_ERROR("FOR CAMERA \"%s\" VIEW MODE \"%s\" NOT UNDERSTOOD", m_name.c_str(), vm.c_str());
        AF_ERROR("VALID MODES ARE: \n%s\n%s", view_mode_enum_to_str(ViewMode::MONO).c_str(), view_mode_enum_to_str(ViewMode::STEREO).c_str());
    }

    if (np != m_near_plane ||
            fp != m_far_plane ||
            fva != m_field_view_angle ||
            ovw != m_orthographic_view_width ||
            ses != m_stereo_eye_separation ||
            sfl != m_stereo_focal_length ||
            pt_enum != m_projection_type ||
            vm_enum != m_view_mode ||
            pn.compare(m_State.parent_name.data) !=0){
        m_paramsChanged = true;
        AF_INFO("PARAMS CHANGED FOR \"%s\"", m_name.c_str());
    }

    // Finally update the local copies of the params
    m_near_plane = np;
    m_far_plane = fp;
    m_field_view_angle = fva;
    m_orthographic_view_width = ovw;
    m_stereo_eye_separation = ses;
    m_stereo_focal_length = sfl;
    m_projection_type = pt_enum;
    m_view_mode = vm_enum;
    m_State.parent_name.data = pn;
}

Camera::Camera(std::string a_name, std::string a_namespace, int a_freq_min, int a_freq_max, double time_out):
    CameraRosCom(a_name, a_namespace, a_freq_min, a_freq_max, time_out){
    m_base_prefix = a_namespace + a_name + '/';
}

void Camera::cur_position(double px, double py, double pz){
    m_trans.setOrigin(tf2::Vector3(px, py, pz));
    m_State.pose.position.x = px;
    m_State.pose.position.y = py;
    m_State.pose.position.z = pz;
}

void Camera::cur_orientation(double roll, double pitch, double yaw){
    tf2::Quaternion rot_quat;
    rot_quat.setRPY(roll, pitch, yaw);
    m_trans.setRotation(rot_quat);
    m_State.pose.orientation = tf2::toMsg(rot_quat);
}

void Camera::cur_orientation(double qx, double qy, double qz, double qw){
    tf2::Quaternion rot_quat(qx, qy, qz, qw);
    m_trans.setRotation(rot_quat);
    m_State.pose.orientation = tf2::toMsg(rot_quat);
}


extern "C"{

Camera* create_camera(std::string a_name, std::string a_namespace="/ambf_comm/", int a_min_freq=50, int a_max_freq=1000, double time_out=0.5){
    return new Camera(a_name, a_namespace, a_min_freq, a_max_freq, time_out);
}

void destroy_camera(Camera* obj){
    delete obj;
}

}
}
