function [x, fx] = fminbnd (f, a, b, options, varargin)
  % Stand-in: Octave's fminbnd does not pass extra arguments to the function.
  % Golden-section search with MATLAB's default tolerance on x (1e-4).
  ratio = (sqrt (5) - 1) / 2;
  c = b - ratio * (b - a);
  d = a + ratio * (b - a);
  fc = f (c, varargin{:});
  fd = f (d, varargin{:});
  while (b - a > 1e-4)
    if (fc < fd)
      b = d; d = c; fd = fc;
      c = b - ratio * (b - a);
      fc = f (c, varargin{:});
    else
      a = c; c = d; fc = fd;
      d = a + ratio * (b - a);
      fd = f (d, varargin{:});
    end
  end
  x = (a + b) / 2;
  fx = f (x, varargin{:});
end
