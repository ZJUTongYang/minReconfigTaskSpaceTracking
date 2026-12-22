classdef StandInBody < handle
    % One link of the stand-in rigid body tree.
    properties
        Name
        Parent      % index of the parent body, 0 = robot base
        Origin      % 4x4 fixed transform parent -> joint
        Axis        % joint axis, [] for a fixed joint
        Limits
        Collisions = {}
    end
    methods
        function b = StandInBody(name, parent, xyz, rpy, ax, limits)
            b.Name = name;
            b.Parent = parent;
            b.Origin = trvec2tform(xyz) * axang2tform([0 0 1 rpy(3)]) * ...
                axang2tform([0 1 0 rpy(2)]) * axang2tform([1 0 0 rpy(1)]);
            b.Axis = ax;
            b.Limits = limits;
        end
    end
end
