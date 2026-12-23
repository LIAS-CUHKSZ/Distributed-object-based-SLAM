% Draw new noise for a simulation data set: same paths, objects, graph and
% standard deviations as in the authors' file, other random numbers.
% The models are those of gen_measurement_SE3.m and IMU_gendata.m.
% Environment: DINCI_IN, DINCI_NEW (files), DINCI_SEED.
load (getenv ('DINCI_IN'));
seed = str2double (getenv ('DINCI_SEED'));
rand ('twister', seed);
randn ('twister', seed);
for i = 1:numel (Robot)
  Robot(i).IMU_data = IMU_gendata (Robot(i).real_path, b_g_real, b_a_real, sigma_g, sigma_a, dti);
end
stride = round (dt_object / dti);
for n = 1:numel (m_data)
  k = (n - 1) * stride + 1;
  if (k > numel (Robot(1).real_path)), break; end
  for i = 1:numel (Robot)
    Ti = Robot(i).real_path(k).T;
    for q = 1:m_data(n).robot(i).feature_flag
      Tf = landmarks(m_data(n).robot(i).m_feature(q).index).T;
      m_data(n).robot(i).m_feature(q).T = se3_exp (randn (6, 1) * sigma_if(i)) * invT (Ti) * Tf;
    end
    for q = 1:numel (m_data(n).robot(i).index)
      Tj = Robot(m_data(n).robot(i).index(q)).real_path(k).T;
      m_data(n).robot(i).m_inter(q).m = invT (Ti) * se3_exp (randn (6, 1) * sigma_ij(i)) * Tj;
    end
  end
end
save ('-v7', getenv ('DINCI_NEW'), 'A', 'Eff_Range', 'Robot', 'T_WORKING', 'b_a_real', 'b_g_real', 'dti', 'dt_object', 'landmarks', 'm_data', 'sigma_a', 'sigma_g', 'sigma_ba', 'sigma_bg', 'sigma_cam', 'sigma_if', 'sigma_ij');
