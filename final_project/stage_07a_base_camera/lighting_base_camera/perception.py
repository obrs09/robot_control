"""Give the two instances of the existing camera/detector their own ROS topics."""
from launch_ros.actions import Node


def camera_nodes(name, raw, optical, camera, tag, tracking, *, control_source):
    prefix='/'+name
    topics=['/vision/image', '/vision/camera_info', '/tags/detections', '/tags/debug_image']
    remaps=[(topic,prefix+topic) for topic in topics]

    def node(package, executable, params, extra=()):
        return Node(package=package, executable=executable, name=name+'_'+executable,
                    output='screen', additional_env={'OPENBLAS_NUM_THREADS':'1'},
                    parameters=[dict(use_sim_time=True, **params)], remappings=remaps+list(extra))

    calibration={k:camera[k] for k in ('width','height','horizontal_fov')}
    calibration['optical_frame']=optical
    detector=dict(tag_size=float(tag['size']), min_side_px=float(tracking['min_side_px']),
                  max_error_px=float(tracking['max_error_px']))
    actions=[node('lighting_camera','camera_parameters',calibration,[('/camera/image_raw',raw)]),
             node('lighting_tag_perception','apriltag_detector',detector)]
    if control_source:
        actions.append(node('lighting_tag_perception','target_tracker',
                            dict(target_id=int(tag['id']), base_frame=tracking['base_frame'],
                                 optical_frame=optical, timeout_sec=float(tracking['timeout_sec']))))
    return actions
