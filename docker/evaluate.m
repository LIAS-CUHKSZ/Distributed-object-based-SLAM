% Runs after a main script: errors per robot, per object, and the curves.
% The errors are those of the authors' cal_norm_error (Table I and II of the
% paper: mean over the steps for each robot, then mean over the robots). The
% objects are compared at the last step; ATE_ALL.m gives the norm over all of
% them, not the mean.
out_dir = getenv ('DINCI_OUT');
tag = getenv ('DINCI_TAG');
for k = 1:5
  res = eval_result (k, method1, method2, method3, method4, method5);
  if (isempty (res)), continue; end
  n = numel (res);
  curve_p = []; curve_r = []; mean_p = zeros (1, n); mean_r = zeros (1, n);
  obj_p = []; obj_r = [];
  for i = 1:n
    est = get_estimator_T (res(i).X);
    [er, ep] = cal_norm_error (est, real_path_all(i).rp);
    curve_p(:,i) = ep(:); curve_r(:,i) = er(:);
    mean_p(i) = mean (ep); mean_r(i) = mean (er);
    if (isfield (res, 'Xobj') && ! isempty (res(i).Xobj))
      for q = 1:numel (res(i).obj_inorder)
        idx = res(i).obj_inorder(q);
        if (idx > numel (landmarks) || isempty (landmarks(idx).T)), continue; end
        E1.T = res(i).Xobj(q).T; E2.T = landmarks(idx).T;
        [oer, oep] = cal_norm_error (E1, E2);
        obj_p(end+1) = oep; obj_r(end+1) = oer;
      end
    end
  end
  printf ('[eval] %s method%d pos %s avg %.4f\n', tag, k, sprintf ('%.4f ', mean_p), mean (mean_p));
  printf ('[eval] %s method%d rot %s avg %.4f\n', tag, k, sprintf ('%.4f ', mean_r), mean (mean_r));
  printf ('[eval] %s method%d objects %d pos %.4f rot %.4f norm over all %.4f %.4f\n', tag, k, numel (obj_p), mean (obj_p), mean (obj_r), norm (obj_p), norm (obj_r));
  dlmwrite (fullfile (out_dir, sprintf ('%s_method%d.csv', tag, k)), [curve_p curve_r], 'precision', '%.8g');
end
% Consistency of the last method that ran (its covariances are still in
% P_robots): NEES of the pose with the right invariant error, divided by 6.
% A consistent filter gives about 1.
res = eval_result (find (Method, 1, 'last'), method1, method2, method3, method4, method5);
nees = [];
for i = 1:numel (res)
  for m = 2:numel (N_update_set)
    P = P_robots(i).P_last(N_update_set(m) + 1).P(1:6,1:6);
    Test = [res(i).X(m).Rimu, res(i).X(m).pimu(:); 0 0 0 1];
    xi = se3_log (real_path_all(i).rp(m).T * invT (Test));
    nees(m-1,i) = real (xi' * (P \ xi)) / 6;
  end
end
printf ('[eval] %s NEES/6 of method%d per robot: median %s mean %s\n', tag, find (Method, 1, 'last'), sprintf ('%.3g ', median (nees)), sprintf ('%.3g ', mean (nees)));
