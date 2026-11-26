function plot_headway_sweep(csvfile, pngfile)
% PLOT_HEADWAY_SWEEP  Figure from a headway-sweep CSV (no need to rerun the sweep).
%   plot_headway_sweep                       -> headway_sweep.csv    -> headway_sweep.png (v3)
%   plot_headway_sweep('headway_sweep_v4.csv') -> headway_sweep_v4.png (v4)
%   plot_headway_sweep('headway_sweep_v5.csv') -> headway_sweep_v5.png (v5)
% Works for any number of loss columns named hmin_<setting>.
  if nargin < 1 || isempty(csvfile), csvfile = 'headway_sweep.csv'; end
  if nargin < 2 || isempty(pngfile), pngfile = strrep(csvfile, '.csv', '.png'); end

  fid = fopen(csvfile); hdr = strsplit(strtrim(fgetl(fid)), ',');
  nL = numel(hdr) - 1;
  C = textscan(fid, ['%s' repmat(' %f', 1, nL)], 'Delimiter', ','); fclose(fid);
  names = C{1}; H = cell2mat(C(2:end));
  known = {'hmin_noloss', 'no V2X loss'; 'hmin_ge', 'Gilbert-Elliott V2X loss'; ...
           'hmin_ge_outage', 'GE V2X loss + radar outage'; ...
           'hmin_ge_long', 'GE V2X loss + long radar outage'};
  leg = hdr(2:end);
  for q = 1:nL
    w = find(strcmp(known(:,1), hdr{q+1}));
    if ~isempty(w), leg{q} = known{w,2}; end
  end

  hmax = 1.6; Hp = H; Hp(isnan(Hp)) = hmax + 0.15;      % "no safe h found" drawn past the grid
  figure('Color', 'w', 'Position', [100 100 780 120 + 45*numel(names)]);
  barh(Hp); grid on; box on;
  set(gca, 'YTick', 1:numel(names), 'YTickLabel', names, 'YDir', 'reverse');
  xlim([0 hmax + 0.35]);
  hold on; plot([hmax hmax], [0.4 numel(names)+0.6], 'k--', 'HandleVisibility', 'off');
  w = 0.8/nL;                                            % grouped-bar offsets
  for m = 1:numel(names)
    for L = 1:nL
      if isnan(H(m,L))
        text(hmax + 0.17, m + (L - (nL+1)/2)*w, '>1.6', 'FontSize', 8, 'HorizontalAlignment', 'left');
      end
    end
  end
  xlabel('Minimum safe time headway h [s]  (gap \geq 1 m, \gamma_a \leq 1.01)');
  legend(leg, 'Location', 'northeast');
  title('Sensing scheme vs minimum safe headway (stop-and-go, empirical)');
  print(gcf, pngfile, '-dpng', '-r150');
end
