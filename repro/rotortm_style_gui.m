function rotortm_style_gui(window)
% Apply the RotorTM light palette and place the window on screen.
white=[1 1 1]; black=[0 0 0];
if isprop(window,'Theme')
 window.Theme='light';
end
window.Color=white;
components=findall(window);
for index=1:numel(components)
 component=components(index);
 if isprop(component,'BackgroundColor'), component.BackgroundColor=white; end
 if isprop(component,'FontColor'), component.FontColor=black; end
 if isprop(component,'ForegroundColor'), component.ForegroundColor=black; end
 if isa(component,'matlab.ui.control.Button') || isa(component,'matlab.ui.control.StateButton')
  component.BackgroundColor=black;
  component.FontColor=white;
 end
end
% Compute the position from the current monitor instead of saved coordinates.
movegui(window,'center');
end
