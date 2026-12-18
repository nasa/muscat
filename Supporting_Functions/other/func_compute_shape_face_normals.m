%% [ ] Methods: Compute Shape Face Normals
% Outward unit normal of each face of a triangulated shape. Called once by the True_SC_Body constructor for each shape
% model (the normals are used by True_SC_SRP).
% Coincident vertices are merged and the shape is split into parts (faces joined through edges shared by exactly two
% faces), as in func_compute_shape_mass_properties.
% - Face of a closed part with a nonzero volume: the faces of the part are oriented consistently and the normal points
%   out of the part (correct for any shape, convex or not, and for shapes made of several parts).
% - Any other face (open or flat part): the normal points away from the centroid of the shape's vertices.
% Inputs:
% - Vertices [m] : n x 3, in the body frame B
% - Faces [integer] : f x 3, vertex indices of each triangle
% Outputs:
% - Face_normal [unit vector] : f x 3, in the body frame B, one row per face of Faces
% - num_face_centroid_rule [integer] : number of faces whose normal used the centroid rule

function [Face_normal, num_face_centroid_rule] = func_compute_shape_face_normals(Vertices, Faces)

num_face_in = size(Faces, 1);
size_shape = norm(max(Vertices, [], 1) - min(Vertices, [], 1)); % [m]
[V, ~, i_merged] = uniquetol(Vertices, 1e-9, 'ByRows', true, 'DataScale', max(size_shape, eps));
F_all = reshape(i_merged(Faces), [], 3);

% Centroid rule for every face (kept where no closed part applies)
a = Vertices(Faces(:,1),:); b = Vertices(Faces(:,2),:); c = Vertices(Faces(:,3),:);
raw = cross(a - c, b - c, 2); % cross(V1 - V3, V2 - V3)
raw_norm = vecnorm(raw, 2, 2);
Face_normal = raw./max(raw_norm, eps);
out = (a + b + c)/3 - mean(Vertices, 1);
flip_centroid = dot(out, Face_normal, 2) < 0;
Face_normal(flip_centroid, :) = -Face_normal(flip_centroid, :);
done = false(num_face_in, 1);

% Unique faces with a nonzero area
[~, i_unique, i_face_of] = unique(sort(F_all, 2), 'rows', 'stable');
F = F_all(i_unique, :);
keep = raw_norm(i_unique) > 2e-12*max(size_shape, eps)^2;
F = F(keep, :); i_unique = i_unique(keep);
num_face = size(F, 1);
if num_face > 0
    E = [F(:,[1 2]); F(:,[2 3]); F(:,[3 1])];
    face_of_edge = [(1:num_face)'; (1:num_face)'; (1:num_face)'];
    [~, ~, edge_id] = unique(sort(E, 2), 'rows');
    edges_of = accumarray(edge_id, (1:3*num_face)', [], @(k) {k});
    is_pair = cellfun(@numel, edges_of) == 2;
    pair_list = cell2mat(edges_of(is_pair)')';
    G = graph(face_of_edge(pair_list(:,1)), face_of_edge(pair_list(:,2)), [], num_face);
    face_part = conncomp(G)';
    map = zeros(max(i_face_of), 1); map(i_face_of(i_unique)) = 1:num_face;
    unique_of_input = map(i_face_of); % index in F of each input face (0 if dropped)
    for i_part = 1:max(face_part)
        f_part = find(face_part == i_part);
        Fp = F(f_part, :);
        Ep = sort([Fp(:,[1 2]); Fp(:,[2 3]); Fp(:,[3 1])], 2);
        [~, ~, id_p] = unique(Ep, 'rows');
        if ~all(accumarray(id_p, 1) == 2), continue, end
        Fo = local_orient(Fp);
        p1 = V(Fo(:,1),:); p2 = V(Fo(:,2),:); p3 = V(Fo(:,3),:);
        vol = sum(dot(p1, cross(p2, p3, 2), 2))/6; % [m^3]
        if abs(vol) <= 1e-9*sum(vecnorm(cross(p2 - p1, p3 - p1, 2), 2, 2)/2)^(3/2), continue, end
        n_part = sign(vol)*cross(p2 - p1, p3 - p1, 2);
        n_part = n_part./vecnorm(n_part, 2, 2);
        for j = 1:numel(f_part)
            rows = find(unique_of_input == f_part(j)); % the input face and its repeats
            Face_normal(rows, :) = repmat(n_part(j,:), numel(rows), 1);
            done(rows) = true;
        end
    end
end
num_face_centroid_rule = sum(~done);

end

function F = local_orient(F)
% Orient the faces of a closed surface consistently: two faces sharing an edge traverse it in opposite directions
num_face = size(F, 1);
E = [F(:,[1 2]); F(:,[2 3]); F(:,[3 1])];
face_of_edge = [(1:num_face)'; (1:num_face)'; (1:num_face)'];
[~, ~, edge_id] = unique(sort(E, 2), 'rows');
edges_of = accumarray(edge_id, (1:3*num_face)', [], @(k) {k});
flip = zeros(num_face, 1);
for i_start = 1:num_face
    if flip(i_start) ~= 0, continue, end
    flip(i_start) = 1;
    queue = i_start;
    while ~isempty(queue)
        f = queue(1); queue(1) = [];
        for k = [f, f + num_face, f + 2*num_face]
            pair = edges_of{edge_id(k)};
            k2 = pair(pair ~= k);
            g = face_of_edge(k2);
            if flip(g) == 0
                flip(g) = flip(f)*(1 - 2*isequal(E(k,:), E(k2,:)));
                queue(end+1) = g; %#ok<AGROW>
            end
        end
    end
end
F(flip == -1, :) = F(flip == -1, [1 3 2]);
end
