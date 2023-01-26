import matplotlib.pyplot as plt


def plot_3d_pose_estimation(distance_list, coordinates, cloud_point_list):
    for i, distance in enumerate(distance_list):
        fig = plt.figure()
        ax = fig.add_subplot(projection='3d')
        xs = coordinates['y'][i]
        ys = coordinates['z'][i]
        zs = coordinates['x'][i]
        ax.scatter(xs, ys, zs, color='green')

        for dim3 in cloud_point_list[i]:
            xs = dim3[1]
            ys = dim3[2]
            zs = dim3[0]
            ax.scatter(xs, ys, zs, color='orange')
        ax.set_xlabel('Y [m]')
        ax.set_ylabel('X [m]')
        ax.set_zlabel('Z [m]')
        ax.set_title('key points matched with point cloud')
        ax.azim = -45
        ax.figure.savefig('./images/matched_keys_3d_plot_' + str(i) + '.png')
        plt.close()
