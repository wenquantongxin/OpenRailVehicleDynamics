import type { Vector3 } from './vehicle_modeling_service_protocol.ts';

type Quaternion = [number, number, number, number];

export interface RecordedSceneFrame {
  sample_index: number;
  time_nanoseconds: number;
  time_seconds: number;
  bodies: {
    position_meters: Vector3;
    orientation_wxyz: Quaternion;
    linear_velocity_meters_per_second: Vector3;
    angular_velocity_radians_per_second: Vector3;
  }[];
  wheel_spin_angles_radians: number[];
}

export type RecordedPart = { body_name: string; name: string } & (
  | { shape: 'box'; appearance: string; center_in_body_frame_meters: Vector3; size_meters: Vector3; corner_radius_meters?: number }
  | { shape: 'sphere'; appearance: string; center_in_body_frame_meters: Vector3; radius_meters: number }
  | { shape: 'cylinder'; appearance: string; start_in_body_frame_meters: Vector3; end_in_body_frame_meters: Vector3; radius_meters: number }
  | { shape: 'axes'; origin_in_body_frame_meters: Vector3; length_meters: number }
);

export interface RecordedFramePose {
  origin_meters: Vector3;
  rotation_wxyz: Quaternion;
}

export interface RecordedWheelSection {
  width_meters: number; back_face_offset_meters: number; flange_height_meters: number; flange_thickness_meters: number;
  rim_depth_meters: number; web_thickness_meters: number; hub_radius_meters: number; hub_length_meters: number;
  rim_marker: boolean;
}

export interface RecordedScene {
  frame_count: number;
  description: {
    nominal_sample_period_seconds: number;
    bodies: { name: string }[];
    wheel_placements: {
      interface_name: string;
      wheel_body_name: string;
      side: 'left' | 'right';
      datum_in_wheel_body_frame_meters: Vector3;
      spin_axis_in_wheel_body_frame: Vector3;
      nominal_rolling_radius_meters: number;
    }[];
  };
  assets: {
    world_markers?: (RecordedFramePose & { name: string })[];
    visual_definition: {
      parts: RecordedPart[];
      wheel_visual?: RecordedWheelSection;
      wheel_sections?: { interfaces: string[]; section: RecordedWheelSection }[];
    } | null;
    track_drawing?: {
      path_frames: RecordedFramePose[];
      path_extension_lengths_meters: [number, number];
      swept_sections: [number, number][][];
      section_frames: RecordedFramePose[][];
    };
  };
}
