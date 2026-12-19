function p = load_proteus_params(stem, expectedRole)
%LOAD_PROTEUS_PARAMS Read config/params/<stem>.json into a struct of SI values.
%   p = load_proteus_params('nominal_g2', 'nominal')
%   p = load_proteus_params('plant_truth_g2', 'plant_truth')  % plant/evaluator only
%   Returns p.<group>.<name> = value. Fails if the file's _meta.role differs
%   from expectedRole, so a truth file can't be loaded as nominal by mistake.
here = fileparts(mfilename('fullpath'));
file = fullfile(here, '..', '..', 'config', 'params', [stem '.json']);
doc = jsondecode(fileread(file));
if ~strcmp(doc.x_meta.role, expectedRole)
    error('proteus:role', '%s has role %s, expected %s', stem, doc.x_meta.role, expectedRole);
end
p = struct();
groups = setdiff(fieldnames(doc), {'x_meta'});
for g = 1:numel(groups)
    grp = doc.(groups{g});
    names = fieldnames(grp);
    for k = 1:numel(names)
        leaf = grp.(names{k});
        r = leaf.range;
        if leaf.value < r(1) || leaf.value > r(2)
            error('proteus:range', '%s.%s = %g outside [%g, %g]', groups{g}, names{k}, leaf.value, r(1), r(2));
        end
        p.(groups{g}).(names{k}) = leaf.value;
    end
end
end
