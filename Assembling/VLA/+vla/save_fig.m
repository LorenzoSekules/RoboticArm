function save_fig(f, p, name)
%VLA.SAVE_FIG  Export a figure as <figures folder>/<name>.png at 200 dpi.
%   Nothing is written if p.out.saveFigures is false. A short retry covers
%   the case of a viewer that holds the previous file open for a moment.
if ~p.out.saveFigures, return; end
if ~exist(p.dir.figures, 'dir'), mkdir(p.dir.figures); end
file = fullfile(p.dir.figures, [name '.png']);
for attempt = 1:3
    try
        exportgraphics(f, file, 'Resolution', 200);
        return
    catch err
        if attempt == 3, rethrow(err); end
        pause(1);
    end
end
end
