function e = rotm2eul_zyx(R)
% ZYX Euler angles (yaw, pitch, roll) of a rotation matrix (helper, not upstream).
e = [atan2(R(2,1),R(1,1)), asin(-R(3,1)), atan2(R(3,2),R(3,3))];
end
