%% [ ] Methods: Compute Shape Mass Properties
% Center of mass and inertia per unit mass about the center of mass of a triangulated shape of uniform density,
% computed from its vertices (any orientation, convex or not). Called once by the True_SC_Body and True_SC_Solar_Panel
% constructors for each shape model.
% Coincident vertices and repeated faces are merged first. The shape is split into parts: faces joined through edges
% shared by exactly two faces (so two boxes touching along an edge are two parts). Each part is
% - a closed surface (every edge of the part shared by two of its faces) enclosing a volume: a uniform solid, exact.
%   The faces are oriented consistently (the input winding may be arbitrary), the part is split into tetrahedra from
%   the origin and their exact moments are summed (Tonon 2005, J. Math. Stat. 1(1):8-11, doi:10.3844/jmssp.2005.8.11);
% - an open surface that is not flat (e.g. a CAD bus without end caps): the uniform solid of its convex hull
%   (an approximation, counted in num_part_approximated);
% - flat (thickness below 1e-3 of its size, e.g. a two-triangle panel): no volume.
% If the parts have a volume, the mass is spread uniformly over that volume (flat parts get no mass; parts must not
% overlap, overlapping volume would be counted twice). If all parts are flat, the shape is a uniform thin shell: the
% mass is spread over the face area, and the exact moments of each triangle are summed (volume = 0).
% Simplex moment used: for a k-simplex of measure M with vertices v_j (k = 2 triangle, k = 3 tetrahedron with one
% vertex at the origin), integral of r r' over the simplex = M/((k+1)(k+2)) (sum_j v_j v_j' + (sum_j v_j)(sum_j v_j)').
% Inputs:
% - Vertices [m] : n x 3, in the body frame B
% - Faces [integer] : f x 3, vertex indices of each triangle
% Outputs:
% - r_CM [m] : 1 x 3, center of mass in the body frame B
% - I_through_r_CM [m^2] : 3 x 3, inertia tensor about r_CM divided by the mass, I/m = trace(C) eye(3) - C with
%   C = E[(r - r_CM)(r - r_CM)'] (products of inertia with a minus sign, as in True_SC_Body)
% - flag_solid [Boolean] : 1 if the mass is spread over a volume, 0 if over the faces (thin shell)
% - num_part_approximated [integer] : number of open, non-flat parts replaced by their convex hull

function [r_CM, I_through_r_CM, flag_solid, num_part_approximated] = func_compute_shape_mass_properties(Vertices, Faces)

% Merge coincident vertices, drop repeated faces and faces with a zero area
size_shape = norm(max(Vertices, [], 1) - min(Vertices, [], 1)); % [m]
[V, ~, i_merged] = uniquetol(Vertices, 1e-9, 'ByRows', true, 'DataScale', max(size_shape, eps));
F = reshape(i_merged(Faces), [], 3);
[~, i_unique] = unique(sort(F, 2), 'rows', 'stable');
F = F(i_unique, :);
face_area = local_area(V, F); % [m^2]
keep = face_area > 1e-12*max(size_shape, eps)^2;
F = F(keep, :); face_area = face_area(keep);
num_face = size(F, 1);
if num_face == 0
    error('Shape model has no face with a nonzero area!')
end

% Parts: faces joined through edges shared by exactly two faces
E = [F(:,[1 2]); F(:,[2 3]); F(:,[3 1])]; % directed edge k belongs to face face_of_edge(k)
face_of_edge = [(1:num_face)'; (1:num_face)'; (1:num_face)'];
[~, ~, edge_id] = unique(sort(E, 2), 'rows');
edges_of = accumarray(edge_id, (1:3*num_face)', [], @(k) {k});
is_pair = cellfun(@numel, edges_of) == 2;
pair_list = reshape(cell2mat(edges_of(is_pair)'), 2, [])'; % 0 x 2 if no edge is shared (e.g. a single triangle)
G = graph(face_of_edge(pair_list(:,1)), face_of_edge(pair_list(:,2)), [], num_face);
face_part = conncomp(G)';
num_part = max(face_part);

% Moments of each part: [volume, first moment (1 x 3), second moment (3 x 3)]
part_volume = zeros(num_part, 1); % [m^3]
part_first = zeros(num_part, 3); % [m^4]
part_second = zeros(3, 3, num_part); % [m^5]
num_part_approximated = 0;
for i_part = 1:num_part
    f_part = find(face_part == i_part);
    Fp = F(f_part, :);
    Ep = sort([Fp(:,[1 2]); Fp(:,[2 3]); Fp(:,[3 1])], 2);
    [~, ~, id_p] = unique(Ep, 'rows');
    flag_closed = all(accumarray(id_p, 1) == 2);
    part_scale = sum(face_area(f_part))^(3/2); % [m^3]
    vol = 0;
    if flag_closed
        Fp = local_orient(Fp);
        [vol, m1, m2] = local_solid_moments(V, Fp);
    end
    if ~flag_closed || abs(vol) <= 1e-9*part_scale
        % Open (or closed but flat) part: convex hull, if the part is not flat
        P = V(unique(Fp(:)), :);
        vol = 0;
        sv = svd(P - mean(P, 1)); % flat if the thickness is below 1e-3 of the size of the part
        if size(P, 1) >= 4 && sv(min(3, end)) > 1e-3*sv(1)
            Fh = convhulln(P);
            [vol, m1, m2] = local_solid_moments(P, local_orient(Fh));
            if ~flag_closed && abs(vol) > 1e-9*part_scale
                num_part_approximated = num_part_approximated + 1;
            end
        end
    end
    if abs(vol) > 1e-9*part_scale
        sgn = sign(vol); % outward or inward orientation of the whole part
        part_volume(i_part) = sgn*vol; part_first(i_part,:) = sgn*m1; part_second(:,:,i_part) = sgn*m2;
    end
end

volume = sum(part_volume); % [m^3]
flag_solid = volume > 0;
if flag_solid
    % Uniform solid over the volume of the parts
    r_CM = sum(part_first, 1)/volume; % [m]
    C = sum(part_second, 3)/volume - r_CM'*r_CM; % [m^2] covariance about the center of mass
else
    % Uniform thin shell: sum of triangles
    a = V(F(:,1),:); b = V(F(:,2),:); c = V(F(:,3),:); s = a + b + c;
    total_area = sum(face_area); % [m^2]
    r_CM = sum(face_area .* s/3, 1)/total_area; % [m]
    second_moment = zeros(3,3); % integral of r r' dA [m^4]
    for i = 1:num_face
        second_moment = second_moment + (face_area(i)/12) * (a(i,:)'*a(i,:) + b(i,:)'*b(i,:) + c(i,:)'*c(i,:) + s(i,:)'*s(i,:));
    end
    C = second_moment/total_area - r_CM'*r_CM; % [m^2]
end

C = (C + C')/2;
I_through_r_CM = trace(C)*eye(3) - C; % [m^2]

end

%% Local functions

function A = local_area(V, F)
% Area of each triangle [m^2]
A = 0.5*vecnorm(cross(V(F(:,2),:) - V(F(:,1),:), V(F(:,3),:) - V(F(:,1),:), 2), 2, 2);
end

function F = local_orient(F)
% Orient the faces of a closed surface consistently: two faces sharing an edge traverse it in opposite directions
num_face = size(F, 1);
E = [F(:,[1 2]); F(:,[2 3]); F(:,[3 1])];
face_of_edge = [(1:num_face)'; (1:num_face)'; (1:num_face)'];
[~, ~, edge_id] = unique(sort(E, 2), 'rows');
edges_of = accumarray(edge_id, (1:3*num_face)', [], @(k) {k});
flip = zeros(num_face, 1); % 0 = not visited, +1 = keep, -1 = reverse the winding
for i_start = 1:num_face
    if flip(i_start) ~= 0, continue, end
    flip(i_start) = 1;
    queue = i_start;
    while ~isempty(queue)
        f = queue(1); queue(1) = [];
        for k = [f, f + num_face, f + 2*num_face] % the three directed edges of face f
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

function [vol, m1, m2] = local_solid_moments(V, F)
% Signed volume [m^3], first moment [m^4] and second moment integral r r' dV [m^5] of a consistently oriented closed
% surface, as the sum of the tetrahedra (0, a, b, c)
a = V(F(:,1),:); b = V(F(:,2),:); c = V(F(:,3),:); s = a + b + c;
tet_volume = dot(a, cross(b, c, 2), 2)/6;
vol = sum(tet_volume);
m1 = sum(tet_volume .* s/4, 1);
m2 = zeros(3,3);
for i = 1:size(F, 1)
    m2 = m2 + (tet_volume(i)/20) * (a(i,:)'*a(i,:) + b(i,:)'*b(i,:) + c(i,:)'*c(i,:) + s(i,:)'*s(i,:));
end
end
