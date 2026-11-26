"""Bind unchanged recorded production perception settings and source defaults."""
import argparse
import json
from pathlib import Path

from .evidence import reference,write_new
from .transport import parameter_tree


def extract(path):
    params=parameter_tree(json.loads(Path(path).read_bytes())['parameters'])
    remote=params['grasp_6d']['remote'];g=remote['gripper_geometry']
    geometry=dict(support_bbox_expand_ratio=remote.get('support_bbox_expand_ratio',.30),
        support_distance_threshold_m=remote.get('support_distance_threshold_m',remote.get('target_cloud_support_plane_inlier_distance_m',.004)),
        voxel_size_m=remote.get('target_cloud_voxel_size_m',.0025),
        min_support_points=remote.get('geometry_min_support_points',200),
        min_object_points=remote.get('geometry_min_object_points',remote.get('target_cloud_min_points',120)),
        min_size_m=remote.get('geometry_min_size_m',.005),max_size_m=remote.get('geometry_max_size_m',.600),
        max_height_m=remote.get('geometry_max_height_m',.500),
        outlier_neighbors=remote.get('target_cloud_outlier_neighbors',16),
        outlier_std_ratio=remote.get('target_cloud_outlier_std_ratio',2.),
        support_minimum_span_m=max(g['finger_box_xyz_m'][0],g['max_inner_gap_m']+2*g['finger_box_xyz_m'][1])+2*g.get('support_clearance_m',.003))
    work=Path(__file__).resolve().parents[1]
    return dict(unknown_perception=params['unknown_perception'],geometry=geometry,
        configuration_source=dict(record=reference(path),
            original_geometry_call=reference(work/'src/alicia_flexible_grasp_supervisor/scripts/remote_grasp6d_node.py'),
            original_perception_defaults=reference(work/'src/alicia_grasp_modes/src/alicia_grasp_modes/tabletop.py'),
            defaults_scope='unchanged constructor/call defaults for fields absent from recorded flat parameters'))


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--record',type=Path,required=True)
    args=p.parse_args()
    print(json.dumps(extract(args.record),ensure_ascii=False,indent=2))


if __name__=='__main__':main()
