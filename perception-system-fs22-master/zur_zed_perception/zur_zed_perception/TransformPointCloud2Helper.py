import math

from image_geometry import PinholeCameraModel
from sensor_msgs.msg import PointCloud2, PointField
import numpy as np
from std_msgs.msg import Header

DUMMY_FIELD_PREFIX = '__'

type_mappings = [(PointField.INT8, np.dtype('int8')), (PointField.UINT8, np.dtype('uint8')),
                 (PointField.INT16, np.dtype('int16')),
                 (PointField.UINT16, np.dtype('uint16')), (PointField.INT32, np.dtype('int32')),
                 (PointField.UINT32, np.dtype('uint32')),
                 (PointField.FLOAT32, np.dtype('float32')), (PointField.FLOAT64, np.dtype('float64'))]
pftype_to_nptype = dict(type_mappings)
nptype_to_pftype = dict((nptype, pftype) for pftype, nptype in type_mappings)

pftype_sizes = {PointField.INT8: 1, PointField.UINT8: 1, PointField.INT16: 2, PointField.UINT16: 2,
                PointField.INT32: 4, PointField.UINT32: 4, PointField.FLOAT32: 4, PointField.FLOAT64: 8}


class TransformPointCloud2Helper:

    def __init__(self, point_cloud_msg: PointCloud2, img: np, camera_model: PinholeCameraModel):
        self.corresponding_img = img
        self.point_cloud_msg_ = point_cloud_msg
        self.point_cloud_data_np_ = self.pointcloud2_to_xyz_array(point_cloud_msg)
        self.nof_points_point_cloud_ = self.point_cloud_data_np_.shape[0]
        self.width_img_ = img.shape[0]
        self.height_img_ = img.shape[1]
        self.nof_total_pixel_img_ = self.width_img_ * self.height_img_
        self.point_cloud_height_ = math.sqrt((self.height_img_ ** 2 * self.nof_points_point_cloud_) / self.nof_total_pixel_img_)
        self.point_cloud_width_ = self.width_img_ / self.height_img_ * self.point_cloud_height_
        self.point_cloud_cropped_ = np.zeros(self.point_cloud_data_np_.shape)
        self.camera_model_ = camera_model
        if camera_model is not None:
            self.depth_img_ = self.get_pixel_coordinates_for_img()


    def get_pixel_coordinates_for_img(self):
        point_cloud_with_rgb = self.point_cloud_data_np_
        pixel_index_of_points = np.zeros((point_cloud_with_rgb.shape[0], 2), dtype=float)
        for row_index in range(point_cloud_with_rgb.shape[0]):
            point = (
            point_cloud_with_rgb[row_index, 1], point_cloud_with_rgb[row_index, 2], point_cloud_with_rgb[row_index, 0])
            point_transformed = self.camera_model_.project3dToPixel(point)
            pixel_index_of_points[row_index, :] = point_transformed
        return pixel_index_of_points

    def get_cropped_point_cloud(self, parent_frame) -> PointCloud2:
        return self.create_point_cloud_edinbourgh(self.point_cloud_cropped_, parent_frame)

    def create_point_cloud(self, points, parent_frame) -> PointCloud2:
        """ Creates a point cloud message.
        Args:
            points: Nx3 array of xyz positions.
            parent_frame: frame in which the point cloud is defined
        Returns:
            sensor_msgs/PointCloud2 message
        Code source:
            https://gist.github.com/pgorczak/5c717baa44479fa064eb8d33ea4587e0
        References:
            http://docs.ros.org/melodic/api/sensor_msgs/html/msg/PointCloud2.html
            http://docs.ros.org/melodic/api/sensor_msgs/html/msg/PointField.html
            http://docs.ros.org/melodic/api/std_msgs/html/msg/Header.html
        """
        # In a PointCloud2 message, the point cloud is stored as an byte
        # array. In order to unpack it, we also include some parameters
        # which desribes the size of each individual point.
        points = points.astype('float32')
        ros_dtype = PointField.FLOAT32
        dtype = np.float32
        itemsize = np.dtype(dtype).itemsize  # A 32-bit float takes 4 bytes.

        data = points.astype(dtype).tobytes()

        # The fields specify what the bytes represents. The first 4 bytes
        # represents the x-coordinate, the next 4 the y-coordinate, etc.
        fields = [PointField(
            name=n, offset=i * itemsize, datatype=ros_dtype, count=1)
            for i, n in enumerate(['x', 'y', 'z', 'rgb'])]

        # The PointCloud2 message also has a header which specifies which
        # coordinate frame it is represented in.
        header = Header(frame_id=parent_frame)
        return PointCloud2(
            header=header,
            height=points.shape[1],
            width=points.shape[0],
            is_dense=False,
            is_bigendian=False,
            fields=fields,
            point_step=(itemsize * 4),  # Every point consists of three float32s.
            row_step=(itemsize * 4 * points.shape[0]),
            data=data
        )

    def create_point_cloud_edinbourgh(self, points, parent_frame) -> PointCloud2:
        """ Creates a point cloud message.
        Args:
            points: Nx3 array of xyz positions.
            parent_frame: frame in which the point cloud is defined
        Returns:
            sensor_msgs/PointCloud2 message
        Code source:
            https://gist.github.com/pgorczak/5c717baa44479fa064eb8d33ea4587e0
        References:
            http://docs.ros.org/melodic/api/sensor_msgs/html/msg/PointCloud2.html
            http://docs.ros.org/melodic/api/sensor_msgs/html/msg/PointField.html
            http://docs.ros.org/melodic/api/std_msgs/html/msg/Header.html
        """
        # In a PointCloud2 message, the point cloud is stored as an byte
        # array. In order to unpack it, we also include some parameters
        # which desribes the size of each individual point.
        points = points.astype('float32')
        ros_dtype = PointField.FLOAT32
        dtype = np.float32
        itemsize = np.dtype(dtype).itemsize  # A 32-bit float takes 4 bytes.

        data = points.astype(dtype).tobytes()

        # The fields specify what the bytes represents. The first 4 bytes
        # represents the x-coordinate, the next 4 the y-coordinate, etc.
        fields = [PointField(
            name=n, offset=i * itemsize, datatype=ros_dtype, count=1)
            for i, n in enumerate(['x', 'y', 'z', 'rgb'])]

        # The PointCloud2 message also has a header which specifies which
        # coordinate frame it is represented in.
        print(points.shape)
        header = Header(frame_id=parent_frame)
        return PointCloud2(
            header=header,
            height=1,
            width=points.shape[0],
            is_dense=False,
            is_bigendian=False,
            fields=fields,
            point_step=(itemsize * 4),  # Every point consists of three float32s.
            row_step=(itemsize * 4 * points.shape[0]),
            data=data
        )

    def add_point_cloud_range_to_cropped(self, x1_img: int, y1_img: int, x2_img: int, y2_img: int):
        pixel_coordinates = self.depth_img_
        in_range = np.where(
            (pixel_coordinates[:, 0] >= x1_img - 2 + 5) &
            (pixel_coordinates[:, 1] >= y1_img - 2 - 50) &
            (pixel_coordinates[:, 0] <= x2_img + 2 + 5) &
            (pixel_coordinates[:, 1] <= y2_img + 2 - 50)
        )
        self.point_cloud_cropped_[in_range] = self.point_cloud_data_np_[in_range]

    def get_single_point_edinbourgh(self, x_img: int, y_img: int) -> np:
        pixel_coordinates = self.depth_img_
        in_range = np.where(
            (pixel_coordinates[:, 0] >= x_img - 2 + 5) &
            (pixel_coordinates[:, 0] <= x_img + 2 + 5) &
            (pixel_coordinates[:, 1] >= y_img - 2 - 50) &
            (pixel_coordinates[:, 1] <= y_img + 2 - 50)
        )
        return self.point_cloud_data_np_[in_range]

    def pointcloud2_to_xyz_array(self, point_cloud_msg: PointCloud2, remove_nans=True):
        return self.get_xyz_points(self.pointcloud2_to_array(point_cloud_msg), remove_nans=remove_nans)

    def get_pointcloud2_to_xyz_array(self, remove_nans=True):
        return self.get_xyz_points(self.pointcloud2_to_array(self.point_cloud_msg_), remove_nans)

    def get_xyz_points(self, cloud_array, remove_nans=True, dtype=np.float):
        '''Pulls out x, y, and z columns from the cloud recordarray, and returns
    	a 3xN matrix.
        '''

        # remove crap points
        if remove_nans:
            mask = np.isfinite(cloud_array['x']) & np.isfinite(cloud_array['y']) & np.isfinite(
                cloud_array['z']) & np.isfinite(cloud_array['rgb'])
            cloud_array = cloud_array[mask]

        # pull out x, y, and z values
        points = np.zeros(cloud_array.shape + (4,), dtype=dtype)
        points[..., 0] = cloud_array['x']
        points[..., 1] = cloud_array['y']
        points[..., 2] = cloud_array['z']
        points[..., 3] = cloud_array['rgb']

        return points

    def get_pointcloud2_to_array(self, squeeze=True):
        return self.pointcloud2_to_array(self.point_cloud_msg_, squeeze)

    def pointcloud2_to_array(self, point_cloud_data, squeeze=True):
        ''' Converts a rospy PointCloud2 message to a numpy recordarray

        Reshapes the returned array to have shape (height, width), even if the height is 1.

        The reason for using np.frombuffer rather than struct.unpack is speed... especially
        for large point clouds, this will be <much> faster.
        '''
        # construct a numpy record type equivalent to the point type of this cloud
        dtype_list = self.fields_to_dtype(point_cloud_data.fields, point_cloud_data.point_step)

        # parse the cloud into an array
        cloud_arr = np.frombuffer(point_cloud_data.data, dtype_list)

        # remove the dummy fields that were added
        cloud_arr = cloud_arr[
            [fname for fname, _type in dtype_list if not (fname[:len(DUMMY_FIELD_PREFIX)] == DUMMY_FIELD_PREFIX)]]

        if squeeze and point_cloud_data.height == 1:
            return np.reshape(cloud_arr, (point_cloud_data.width,))
        else:
            return np.reshape(cloud_arr, (point_cloud_data.height, point_cloud_data.width))

    def fields_to_dtype(self, fields, point_step):
        '''Convert a list of PointFields to a numpy record datatype.
        '''
        offset = 0
        np_dtype_list = []
        for f in fields:
            while offset < f.offset:
                # might be extra padding between fields
                np_dtype_list.append(('%s%d' % (DUMMY_FIELD_PREFIX, offset), np.uint8))
                offset += 1

            dtype = pftype_to_nptype[f.datatype]
            if f.count != 1:
                dtype = np.dtype((dtype, f.count))

            np_dtype_list.append((f.name, dtype))
            offset += pftype_sizes[f.datatype] * f.count

        # might be extra padding between points
        while offset < point_step:
            np_dtype_list.append(('%s%d' % (DUMMY_FIELD_PREFIX, offset), np.uint8))
            offset += 1

        return np_dtype_list

