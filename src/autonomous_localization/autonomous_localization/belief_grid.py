import numpy as np
from scipy.ndimage import map_coordinates, gaussian_filter
from autonomous_localization.range_model import (
    expected_range, MIN_RANGE, MAX_RANGE,
)
from autonomous_localization.lane_model import (
    expected_lane_centres, WIDTH as CAMERA_WIDTH,
)


class BeliefGrid:
    def __init__(
        self,
        initial_x=0.0,
        initial_y=-0.17,
        initial_yaw_deg=0.0,
    ):
        self.x_values = np.linspace(-0.5, 11.5, 121)
        # Numerical support must include uncertainty tails beyond the physical road.
        self.y_values = np.linspace(-1.0, 1.0, 201)
        self.theta_values = np.deg2rad(
            np.arange(-90.0, 90.1, 5.0)
        )

        theta0 = np.deg2rad(initial_yaw_deg)

        if not (
            self.x_values[0] <= initial_x <= self.x_values[-1]
            and self.y_values[0] <= initial_y <= self.y_values[-1]
            and self.theta_values[0] <= theta0 <= self.theta_values[-1]
        ):
            raise ValueError('Initial pose is outside the belief grid')

        self.X, self.Y, self.THETA = np.meshgrid(
            self.x_values,
            self.y_values,
            self.theta_values,
            indexing='ij',
            sparse=True,
        )

        # Provisional initial uncertainty, to be calibrated later.
        sigma_x = 0.10
        sigma_y = 0.05
        sigma_theta = np.deg2rad(5.0)

        self.belief = np.exp(
            -0.5 * (
                ((self.X - initial_x) / sigma_x) ** 2
                + ((self.Y - initial_y) / sigma_y) ** 2
                + ((self.THETA - theta0) / sigma_theta) ** 2
            )
        )

        total = float(self.belief.sum())

        if not np.isfinite(total) or total <= 0.0:
            raise ValueError('Cannot normalize initial belief')

        self.belief /= total

        self.range_prediction = expected_range(
            self.X, self.Y, self.THETA
        )
        self.lane_left_prediction, self.lane_right_prediction = (
            # LaneState contains centre pixels, not detected line endpoints.
            # Invalid frames are skipped; treating only valid frames as endpoint
            # evidence would censor the longitudinal posterior near the finish.
            expected_lane_centres(self.X, self.Y, self.THETA, finite_extent=False)
        )

    def predict(self, distance_m, turn_rad, std_xy_m, std_yaw_rad, *, body_displacement=None):
        values = (distance_m, turn_rad, std_xy_m, std_yaw_rad)

        if not all(np.isfinite(value) for value in values):
            raise ValueError('Prediction inputs must be finite')

        if std_xy_m < 0.0 or std_yaw_rad < 0.0:
            raise ValueError('Motion noise cannot be negative')

        if body_displacement is None and all(value == 0.0 for value in values):
            return

        step_x = self.x_values[1] - self.x_values[0]
        step_y = self.y_values[1] - self.y_values[0]
        step_theta = self.theta_values[1] - self.theta_values[0]

        travel = distance_m * np.sinc(
            turn_rad / (2.0 * np.pi)
        )

        if body_displacement is None:
            forward = travel * np.cos(0.5 * turn_rad)
            left = travel * np.sin(0.5 * turn_rad)
        else:
            if len(body_displacement) != 2 or not np.isfinite(body_displacement).all():
                raise ValueError('Body displacement must contain two finite values')
            forward, left = body_displacement

        # Rotate integrated body displacement by the previous heading.
        heading = self.THETA - turn_rad
        source_x = self.X - forward*np.cos(heading) + left*np.sin(heading)
        source_y = self.Y - forward*np.sin(heading) - left*np.cos(heading)
        source_theta = self.THETA - turn_rad

        coordinates = np.broadcast_arrays(
            (source_x - self.x_values[0]) / step_x,
            (source_y - self.y_values[0]) / step_y,
            (source_theta - self.theta_values[0]) / step_theta,
        )

        prediction = map_coordinates(
            self.belief,
            coordinates,
            order=1,
            mode='constant',
            cval=0.0,
            prefilter=False,
        )

        prediction = gaussian_filter(
            prediction,
            sigma=(
                std_xy_m / step_x,
                std_xy_m / step_y,
                std_yaw_rad / step_theta,
            ),
            mode='constant',
            cval=0.0,
        )

        total = float(prediction.sum())

        if not np.isfinite(total) or total < 0.99:
            raise ValueError(
                f'Prediction lost probability outside the grid (retained={total:.6f})'
            )

        self.belief = prediction / total

    def correct_range(self, measured_m, sigma_m=0.05):
        """Apply a Task 2 range likelihood; sigma is provisional, in metres."""
        if not np.isfinite(sigma_m) or sigma_m <= 0.0:
            raise ValueError('Range uncertainty must be positive')

        no_echo = np.isposinf(measured_m)

        if not no_echo and (
            not np.isfinite(measured_m)
            or not MIN_RANGE <= measured_m <= MAX_RANGE
        ):
            raise ValueError('Invalid range measurement')

        predicted = self.range_prediction

        if no_echo:
            likelihood = np.where(
                np.isposinf(predicted), 0.95, 0.05
            )
        else:
            residual = (measured_m - predicted) / sigma_m
            gaussian = np.exp(-0.5 * residual**2)
            gaussian /= sigma_m * np.sqrt(2.0 * np.pi)

            # A small outlier component tolerates unexpected echoes.
            likelihood = (
                0.95 * gaussian
                + 0.05 / (MAX_RANGE - MIN_RANGE)
            )

        # Sensor positions inside an obstacle are impossible.
        likelihood = np.where(
            predicted >= MIN_RANGE, likelihood, 0.0
        )

        posterior = self.belief * likelihood
        total = float(posterior.sum())

        if not np.isfinite(total) or total <= 0.0:
            raise ValueError('Cannot normalize range correction')

        self.belief = posterior / total
    def correct_lanes(self, left_px, right_px, sigma_px=8.0):
        if not np.isfinite(sigma_px) or sigma_px <= 0.0:
            raise ValueError('Lane uncertainty must be positive')

        if (not np.isfinite(left_px) or not np.isfinite(right_px)
                or not 0.0 <= left_px < right_px <= CAMERA_WIDTH - 1):
            raise ValueError('Invalid lane centres')

        predicted_left = self.lane_left_prediction
        predicted_right = self.lane_right_prediction

        visible = (
            np.isfinite(predicted_left)
            & np.isfinite(predicted_right)
        )

        dl = np.where(
            visible, (left_px - predicted_left) / sigma_px, 0.0
        )
        dr = np.where(
            visible, (right_px - predicted_right) / sigma_px, 0.0
        )

        # المركزان يستخدمان الخط الأوسط، لذلك أخطاؤهما مرتبطة.
        rho = 0.5
        squared_error = (
            dl*dl - 2.0*rho*dl*dr + dr*dr
        ) / (1.0 - rho*rho)

        gaussian = np.exp(-0.5 * squared_error)
        gaussian /= (
            2.0 * np.pi * sigma_px**2 * np.sqrt(1.0 - rho*rho)
        )
        gaussian = np.where(visible, gaussian, 0.0)

        # نسمح بنسبة صغيرة من القراءات غير المتوقعة.
        likelihood = (
            0.95 * gaussian + 0.05 * 2.0 / CAMERA_WIDTH**2
        )

        posterior = self.belief * likelihood
        total = float(posterior.sum())

        if not np.isfinite(total) or total <= 0.0:
            raise ValueError('Cannot normalize lane correction')

        self.belief = posterior / total

    def pose_statistics(self):
        """Return posterior mean and ROS covariance: x, y, z, roll, pitch, yaw."""
        total = float(self.belief.sum())
        if not np.isfinite(total) or total <= 0.0:
            raise ValueError('Invalid belief for pose output')

        p = self.belief / total
        x = float(np.sum(p * self.X))
        y = float(np.sum(p * self.Y))
        angular = p.sum(axis=(0, 1))
        theta = float(np.arctan2(
            np.sum(angular * np.sin(self.theta_values)),
            np.sum(angular * np.cos(self.theta_values)),
        ))

        angle_error = np.arctan2(
            np.sin(self.THETA - theta),
            np.cos(self.THETA - theta),
        )
        errors = (
            (0, self.X - x),
            (1, self.Y - y),
            (5, angle_error),
        )
        covariance = np.zeros((6, 6))
        for i, (axis_i, error_i) in enumerate(errors):
            for axis_j, error_j in errors[i:]:
                value = float(np.sum(p * error_i * error_j))
                covariance[axis_i, axis_j] = value
                covariance[axis_j, axis_i] = value

        # The planar filter does not estimate z, roll or pitch.
        covariance[2, 2] = covariance[3, 3] = covariance[4, 4] = 1e6
        return x, y, theta, covariance.ravel().tolist()

    def most_likely_pose(self):
        i, j, k = np.unravel_index(
            np.argmax(self.belief),
            self.belief.shape,
        )

        return (
            float(self.x_values[i]),
            float(self.y_values[j]),
            float(self.theta_values[k]),
        )