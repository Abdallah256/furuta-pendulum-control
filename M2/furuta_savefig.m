function furuta_savefig(f, file)
%FURUTA_SAVEFIG  Save a figure as a report-ready PNG (always light theme).
try
    theme(f, 'light');          % R2025a+: ignore MATLAB's dark desktop theme
catch
    set(f, 'Color', 'w');
end
drawnow;
exportgraphics(f, file, 'Resolution', 200);
end
