function q = dcm2quat (dcm)
  % Stand-in for the Aerospace Toolbox function: [w x y z], w >= 0.
  % The toolbox takes a coordinate transformation, the transpose of the
  % rotation of the vector.
  K = [dcm(1,1)-dcm(2,2)-dcm(3,3), dcm(1,2)+dcm(2,1), dcm(1,3)+dcm(3,1), dcm(2,3)-dcm(3,2)
       dcm(1,2)+dcm(2,1), dcm(2,2)-dcm(1,1)-dcm(3,3), dcm(2,3)+dcm(3,2), dcm(3,1)-dcm(1,3)
       dcm(1,3)+dcm(3,1), dcm(2,3)+dcm(3,2), dcm(3,3)-dcm(1,1)-dcm(2,2), dcm(1,2)-dcm(2,1)
       dcm(2,3)-dcm(3,2), dcm(3,1)-dcm(1,3), dcm(1,2)-dcm(2,1), trace(dcm)] / 3;
  [V, L] = eig ((K + K') / 2);
  [~, k] = max (diag (L));
  q = V([4 1 2 3], k)';
  if (q(1) < 0)
    q = -q;
  end
end
