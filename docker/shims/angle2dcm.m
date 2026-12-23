function dcm = angle2dcm (r1, r2, r3, order)
  % Stand-in for the Aerospace Toolbox function, order 'ZYX' (the default) only.
  if (nargin > 3 && ! strcmp (order, 'ZYX'))
    error ('angle2dcm: only the order ZYX is supported');
  end
  c = cos ([r1 r2 r3]);
  s = sin ([r1 r2 r3]);
  Rz = [c(1) s(1) 0; -s(1) c(1) 0; 0 0 1];
  Ry = [c(2) 0 -s(2); 0 1 0; s(2) 0 c(2)];
  Rx = [1 0 0; 0 c(3) s(3); 0 -s(3) c(3)];
  dcm = Rx * Ry * Rz;
end
