function report = makeup_model_selected(varargin)
%MAKEUP_MODEL_SELECTED Arrange selected blocks around a connected center.
%   Select blocks in the current Simulink subsystem before calling.
%   Example: report = makeup_model_selected('MinimumSideGap', 200);

parser = inputParser;
parser.addParameter('MinimumSideGap', 200, @(x) isnumeric(x) && isscalar(x) && isfinite(x) && x >= 0);
parser.addParameter('BlockClearance', 40, @(x) isnumeric(x) && isscalar(x) && isfinite(x) && x > 0);
parser.addParameter('BranchGotoDrop', 70);
parser.addParameter('BranchClearance', 18);
parser.parse(varargin{:});
options = parser.Results;

system = gcs;
selectedBlocks = find_system(system, 'SearchDepth', 1, ...
    'Type', 'Block', 'Selected', 'on');
selectedBlocks = localBlockPaths(selectedBlocks, system);
allBlocks = localBlockPaths(find_system(system, 'SearchDepth', 1, 'Type', 'Block'), system);
if numel(selectedBlocks) < 2
    error('Select a center block and connected blocks.');
end

center = findCenter(selectedBlocks);
centerPosition = get_param(center, 'Position');
centerPorts = get_param(center, 'PortHandles');
neighbors = selectedBlocks(~strcmp(selectedBlocks, center));
left = scanConnections(centerPorts, 'Inport', 'left', neighbors);
right = scanConnections(centerPorts, 'Outport', 'right', neighbors);
if isempty(left) && isempty(right)
    error('No selected connection to center.');
end

snapshot = capturePositions(system, allBlocks);
try

leftGap = adaptiveSideGap(left, options);
rightGap = adaptiveSideGap(right, options);
% Keep the central block at its original position, even at negative X.
[leftEdge, leftReference] = referenceColumn(left, 'left', centerPosition, leftGap);
[rightEdge, rightReference] = referenceColumn(right, 'right', centerPosition, rightGap);
[movedLeft, intermediateLeft] = placeSide(left, 'left', ...
    centerPosition, leftGap, leftEdge);
[movedRight, intermediateRight] = placeSide(right, 'right', ...
    centerPosition, rightGap, rightEdge);
connections = [left, right];
movedGoto = placeBranchGotos(connections, centerPosition, options, rightEdge);
routeConnections(connections);
nonLBranches = enforceGotoBranchShape(system, connections, centerPosition, options);
[straightCount, routedCount] = straightenMainLines(system, connections);

report = struct('Center', center, 'MovedLeft', movedLeft, ...
    'MovedRight', movedRight, ...
    'MovedIntermediate', intermediateLeft + intermediateRight, ...
    'MovedGoto', movedGoto, 'LeftReference', leftReference, ...
    'RightReference', rightReference, 'LeftColumnX', leftEdge, ...
    'RightColumnX', rightEdge, 'StraightMainLines', straightCount, ...
    'NonStraightMainLines', routedCount, 'NonLShapeGotoBranches', nonLBranches);
% Verify that no nonselected block or protected subsystem moved.
for k = 1:numel(snapshot.Blocks)
    item = snapshot.Blocks(k);
    if (~any(strcmp(selectedBlocks, item.Path)) || isProtected(item.Path) || strcmp(item.Path, center)) ...
            && ~isequal(get_param(item.Path, 'Position'), item.Position)
        error('Makeup:UnexpectedMove', 'Unexpected move: %s', item.Path);
    end
end
makeup_model_undo_store('push', bdroot(center), snapshot);
catch cause
    for k = 1:numel(snapshot.Blocks)
        item = snapshot.Blocks(k);
        try
            if ~isequal(get_param(item.Path, 'Position'), item.Position)
                set_param(item.Path, 'Position', item.Position);
            end
        catch rollbackError
            warning('Makeup:RollbackFailed', '%s: %s', item.Path, rollbackError.message);
        end
    end
    rethrow(cause);
end
end

function center = findCenter(selectedBlocks)
% Prefer the block connected to the most other selected blocks.
count = numel(selectedBlocks);
neighborCounts = zeros(1, count);
portCounts = zeros(1, count);

for index = 1:count
    block = selectedBlocks{index};
    handles = get_param(block, 'PortHandles');
    blockPorts = signalPorts(handles);
    portCounts(index) = numel(blockPorts);
    neighbors = {};

    for port = blockPorts
        line = scalarHandle(port, 'Line');
        if line == -1
            continue;
        end
        root = rootLine(line);
        endpoints = [scalarHandle(root, 'SrcPortHandle'), destinationPorts(root)];
        for endpoint = endpoints(endpoints > 0)
            if endpoint == port
                continue;
            end
            try
                neighbor = portBlock(endpoint);
            catch
                continue;
            end
            if any(strcmp(selectedBlocks, neighbor)) && ~strcmp(block, neighbor)
                neighbors{end + 1} = neighbor;
            end
        end
    end
    neighborCounts(index) = numel(unique(neighbors));
end

if max(neighborCounts) == 0
    error('No direct selected connections.');
end
candidates = find(neighborCounts == max(neighborCounts));
protected = find(cellfun(@isProtected, selectedBlocks) & neighborCounts > 0);
if numel(protected) == 1
    candidates = protected;
end
if numel(candidates) > 1
    candidates = candidates(portCounts(candidates) == max(portCounts(candidates)));
end
center = selectedBlocks{candidates(1)};
end

function handles = signalPorts(ports)
handles = [];
if isfield(ports, 'Inport')
    handles = [handles, flattenHandles(ports.Inport)];
end
if isfield(ports, 'Outport')
    handles = [handles, flattenHandles(ports.Outport)];
end
end

function connections = scanConnections(centerPorts, portType, side, selectedBlocks)
connections = struct('outerBlock', {}, 'outerPort', {}, ...
    'middleBlock', {}, 'middlePort', {}, 'branchGotoPorts', {}, ...
    'centerPort', {}, 'centerY', {}, 'side', {});
if ~isfield(centerPorts, portType)
    return;
end

for centerPort = reshape(flattenHandles(centerPorts.(portType)), 1, [])
    line = scalarHandle(centerPort, 'Line');
    if line == -1
        continue;
    end
    root = rootLine(line);
    source = scalarHandle(root, 'SrcPortHandle');
    destinations = destinationPorts(root);
    outerBlock = '';
    outerPort = -1;
    middleBlock = '';
    middlePort = -1;
    branchGotoPorts = [];

    if strcmp(side, 'left')
        sourceBlock = portBlock(source);
        if any(strcmp(selectedBlocks, sourceBlock)) && ~isProtected(sourceBlock)
            outerBlock = sourceBlock;
            outerPort = source;
            if isIntermediate(sourceBlock)
                [upstreamBlock, upstreamPort, outputPort] = ...
                    findUpstream(sourceBlock, selectedBlocks);
                if ~isempty(upstreamBlock)
                    middleBlock = sourceBlock;
                    middlePort = outputPort;
                    outerBlock = upstreamBlock;
                    outerPort = upstreamPort;
                end
            end
        end
    elseif numel(destinations) == 1
        destinationBlock = portBlock(destinations);
        if any(strcmp(selectedBlocks, destinationBlock)) && ~isProtected(destinationBlock)
            outerBlock = destinationBlock;
            outerPort = destinations;
            if isIntermediate(destinationBlock)
                [downstreamBlock, downstreamPort, inputPort] = ...
                    findDownstream(destinationBlock, selectedBlocks);
                if ~isempty(downstreamBlock)
                    middleBlock = destinationBlock;
                    middlePort = inputPort;
                    outerBlock = downstreamBlock;
                    outerPort = downstreamPort;
                end
            end
        end
    else
        for destination = destinations
            block = portBlock(destination);
            if any(strcmp(selectedBlocks, block)) && ~isGoto(block) && ~isProtected(block)
                outerBlock = block;
                outerPort = destination;
                if isIntermediate(block)
                    [downstreamBlock, downstreamPort, inputPort] = ...
                        findDownstream(block, selectedBlocks);
                    if ~isempty(downstreamBlock)
                        middleBlock = block;
                        middlePort = inputPort;
                        outerBlock = downstreamBlock;
                        outerPort = downstreamPort;
                    end
                end
                break;
            end
        end
    end

    if numel(destinations) > 1
        for destination = destinations
            block = portBlock(destination);
            if any(strcmp(selectedBlocks, block)) && isGoto(block)
                branchGotoPorts(end + 1) = destination;
            end
        end
    end

    if isempty(outerBlock) && isempty(branchGotoPorts)
        continue;
    end
    centerPortPosition = get_param(centerPort, 'Position');
    connections(end + 1) = struct('outerBlock', outerBlock, ...
        'outerPort', outerPort, 'middleBlock', middleBlock, ...
        'middlePort', middlePort, 'branchGotoPorts', branchGotoPorts, ...
        'centerPort', centerPort, 'centerY', centerPortPosition(2), 'side', side);
end
end

function result = isIntermediate(block)
% Any movable single-input/single-output signal block can be intermediate.
type = get_param(block, 'BlockType');
ports = get_param(block, 'PortHandles');
result = ~isProtected(block) && ~any(strcmp(type, {'Inport','Outport','From','Goto'})) ...
    && numel(flattenHandles(ports.Inport)) == 1 ...
    && numel(flattenHandles(ports.Outport)) == 1;
end

function result = isGoto(block)
result = strcmp(get_param(block, 'BlockType'), 'Goto');
end

function [upstreamBlock, upstreamPort, middleOutput] = findUpstream(block, selectedBlocks)
upstreamBlock = '';
upstreamPort = -1;
ports = get_param(block, 'PortHandles');
middleInput = firstPort(ports.Inport);
middleOutput = firstPort(ports.Outport);
line = scalarHandle(middleInput, 'Line');
if line == -1
    return;
end

source = scalarHandle(rootLine(line), 'SrcPortHandle');
candidate = portBlock(source);
if any(strcmp(selectedBlocks, candidate)) && ~isProtected(candidate)
    upstreamBlock = candidate;
    upstreamPort = source;
end
end

function [downstreamBlock, downstreamPort, middleInput] = findDownstream(block, selectedBlocks)
downstreamBlock = '';
downstreamPort = -1;
ports = get_param(block, 'PortHandles');
middleInput = firstPort(ports.Inport);
middleOutput = firstPort(ports.Outport);
line = scalarHandle(middleOutput, 'Line');
if line == -1
    return;
end

destinations = destinationPorts(rootLine(line));
if numel(destinations) == 1
    candidate = portBlock(destinations);
    if any(strcmp(selectedBlocks, candidate)) && ~isProtected(candidate)
        downstreamBlock = candidate;
        downstreamPort = destinations;
    end
end
end

function gap = adaptiveSideGap(connections, options)
% MinimumSideGap is a lower bound, not a fixed column separation.
% Include actual widths of intermediate blocks and space for signal routing.
gap = options.MinimumSideGap;
clearance = options.BlockClearance;
for connection = connections
    middleWidth = 0;
    if ~isempty(connection.middleBlock)
        p = get_param(connection.middleBlock, 'Position');
        middleWidth = p(3) - p(1);
        gap = max(gap, middleWidth + 2 * clearance);
    end
    if ~isempty(connection.outerBlock)
        p = get_param(connection.outerBlock, 'Position');
        outerWidth = p(3) - p(1);
        % Keep a usable routing corridor for long From/Goto labels.
        if any(strcmp(get_param(connection.outerBlock, 'BlockType'), {'From','Goto'}))
            gap = max(gap, ceil(outerWidth / 2) + clearance);
        end
    end
    for port = connection.branchGotoPorts
        p = get_param(portBlock(port), 'Position');
        branchWidth = p(3) - p(1);
        branchGap = branchWidth + max(5 * options.BranchClearance, 2 * clearance);
        if strcmp(connection.side, 'left')
            if middleWidth > 0
                branchGap = 2 * branchGap + middleWidth;
            end
            gap = max(gap, branchGap);
        else
            gap = max(gap, middleWidth + branchGap + clearance);
        end
    end
end
gap = ceil(gap);
end

function [edge, reference] = referenceColumn(connections, side, centerPosition, gap)
% Use the original X edge of the topmost connected Inport/Outport.
% Expand the entire column outward only if any row needs more space.
isLeft = strcmp(side, 'left');
if isLeft
    preferredType = 'Inport';
    coordinate = 1;
else
    preferredType = 'Outport';
    coordinate = 3;
end
widest = 0;
reference = '';
referenceY = inf;
fallback = '';
fallbackY = inf;
for connection = connections
    blocks = {};
    if ~isempty(connection.outerBlock)
        blocks{end+1} = connection.outerBlock;
    end
    if ~isLeft
        for port = connection.branchGotoPorts
            blocks{end+1} = portBlock(port);
        end
    end
    for k = 1:numel(blocks)
        block = blocks{k};
        p = get_param(block, 'Position');
        widest = max(widest, p(3) - p(1));
        if p(2) < fallbackY
            fallbackY = p(2);
            fallback = block;
        end
        if strcmp(get_param(block, 'BlockType'), preferredType) && p(2) < referenceY
            referenceY = p(2);
            reference = block;
        end
    end
end
if isempty(reference)
    reference = fallback;
end
if isLeft
    edge = centerPosition(1) - gap - widest;
else
    edge = centerPosition(3) + gap + widest;
end
if ~isempty(reference)
    p = get_param(reference, 'Position');
    if isLeft
        edge = min(edge, p(coordinate));
    else
        edge = max(edge, p(coordinate));
    end
end
edge = round(edge);
end

function [movedOuter, movedMiddle] = placeSide(connections, side, centerPosition, ~, columnEdge)
movedOuter = 0;
movedMiddle = 0;
connections = connections(~cellfun(@isempty, {connections.outerBlock}));
if isempty(connections)
    return;
end

isLeft = strcmp(side, 'left');
% Process rows from top to bottom; shared blocks keep their first row.
[~, order] = sort([connections.centerY]);
connections = connections(order);

placed = {};
for connection = connections
    if any(strcmp(placed, connection.outerBlock))
        continue;
    end
    placed{end+1} = connection.outerBlock;
    outerLeft = columnEdge;
    if ~isLeft
        position = get_param(connection.outerBlock, 'Position');
        outerLeft = columnEdge - (position(3) - position(1));
    end
    moveBlockAtPort(connection.outerBlock, connection.outerPort, ...
        outerLeft, connection.centerY);
    movedOuter = movedOuter + 1;

    if isempty(connection.middleBlock)
        continue;
    end
    middlePosition = get_param(connection.middleBlock, 'Position');
    middleWidth = middlePosition(3) - middlePosition(1);
    if isLeft
        outerPosition = get_param(connection.outerBlock, 'Position');
        middleLeft = (outerPosition(3) + centerPosition(1) - middleWidth) / 2;
    else
        middleLeft = (centerPosition(3) + outerLeft - middleWidth) / 2;
    end
    moveBlockAtPort(connection.middleBlock, connection.middlePort, ...
        middleLeft, connection.centerY);
    movedMiddle = movedMiddle + 1;
end
end

function moved = placeBranchGotos(connections, centerPosition, options, rightEdge)
moved = 0;
for connection = connections
    if isempty(connection.branchGotoPorts)
        continue;
    end
    nextY = nextRowBelow(connections, connection.side, connection.centerY);
    if isempty(nextY)
        targetY = connection.centerY + options.BranchGotoDrop;
    else
        targetY = (connection.centerY + nextY) / 2;
    end

    for port = connection.branchGotoPorts
        block = portBlock(port);
        position = get_param(block, 'Position');
        width = position(3) - position(1);
        if strcmp(connection.side, 'right')
            targetLeft = rightEdge - width;
        else
            centerLine = rootLine(scalarHandle(connection.centerPort, 'Line'));
            source = scalarHandle(centerLine, 'SrcPortHandle');
            sourcePosition = get_param(portBlock(source), 'Position');
            % Leave a horizontal lead-in after the vertical drop. The
            % centered position alone can put the Goto under the junction.
            centeredLeft = (sourcePosition(3) + centerPosition(1) - width) / 2;
            leadIn = 2 * options.BranchClearance;
            preferredLeft = centeredLeft + leadIn;

            branch = scalarHandle(port, 'Line');
            if branch ~= -1 && branch ~= centerLine
                points = get_param(branch, 'Points');
                if ~isempty(points)
                    portPosition = get_param(port, 'Position');
                    portOffset = portPosition(1) - position(1);
                    preferredLeft = max(preferredLeft, points(1, 1) + leadIn - portOffset);
                end
            end

            latestLeft = centerPosition(1) - width - options.BranchClearance;
            earliestLeft = sourcePosition(3) + leadIn;
            targetLeft = min(latestLeft, max(earliestLeft, preferredLeft));
        end
        moveBlockAtPort(block, port, targetLeft, targetY);
        moved = moved + 1;
    end
end
end

function routeConnections(connections)
% Route the existing signal trees so signal properties and destinations
% remain attached to their lines.
lineHandles = [];
for connection = connections
    ports = [connection.centerPort, connection.outerPort];
    for port = ports(ports ~= -1)
        line = scalarHandle(port, 'Line');
        if line ~= -1
            lineHandles(end + 1) = rootLine(line);
        end
    end
end

if ~isempty(lineHandles) && ~verLessThan('matlab', '9.6')
    Simulink.BlockDiagram.routeLine(unique(lineHandles));
end
end

function remaining = enforceGotoBranchShape(system, connections, centerPosition, options)
% A Goto branch should drop vertically, then enter the block from its left.
blocks = localBlockPaths(find_system(system, 'SearchDepth', 1, 'Type', 'Block'), system);
branchPorts = unique([connections.branchGotoPorts], 'stable');
remaining = 0;

for port = branchPorts
    block = portBlock(port);
    for attempt = 1:3
        line = scalarHandle(port, 'Line');
        if line == -1 || line == rootLine(line)
            break;
        end
        points = get_param(line, 'Points');
        if isDownThenRight(points)
            break;
        end
        if size(points, 1) < 2
            break;
        end

        junction = points(1, :);
        endpoint = get_param(port, 'Position');
        position = get_param(block, 'Position');
        shift = max([0, junction(1) + max(1, 2 * options.BranchClearance) - endpoint(1), ...
            junction(1) + 1 - position(1)]);
        % Keep the shared right edge of the output column intact.
        canShift = position(3) < centerPosition(1) ...
            && position(3) + shift <= centerPosition(1) - options.BranchClearance;
        if shift > 0 && canShift && attempt < 3
            proposed = position + [shift, 0, shift, 0];
            if isClearBox(blocks, block, proposed)
                set_param(block, 'Position', proposed);
                if ~verLessThan('matlab', '9.6')
                    Simulink.BlockDiagram.routeLine(rootLine(scalarHandle(port, 'Line')));
                end
                continue;
            end
        end

        elbow = [junction(1), endpoint(2)];
        if junction(2) < endpoint(2) && junction(1) < endpoint(1) ...
                && junction(1) < position(1) ...
                && isClearBox(blocks, block, [junction, elbow]) ...
                && isClearBox(blocks, block, [elbow, endpoint])
            try
                set_param(line, 'Points', [junction; elbow; endpoint]);
            catch cause
                if ~isequal(get_param(line, 'Points'), points)
                    rethrow(cause);
                end
            end
        end
        break;
    end

    line = scalarHandle(port, 'Line');
    if line == -1 || line == rootLine(line) || ~isDownThenRight(get_param(line, 'Points'))
        remaining = remaining + 1;
    end
end
end

function result = isDownThenRight(points)
steps = diff(points, 1, 1);
steps = steps(any(steps ~= 0, 2), :);
firstRight = find(steps(:, 1) > 0, 1);
result = ~isempty(firstRight) && firstRight > 1 ...
    && all(steps(1:firstRight-1, 1) == 0 & steps(1:firstRight-1, 2) > 0) ...
    && all(steps(firstRight:end, 1) > 0 & steps(firstRight:end, 2) == 0);
end

function clear = isClearBox(blocks, excludedBlock, box)
clear = true;
for index = 1:numel(blocks)
    block = blocks{index};
    if strcmp(block, excludedBlock)
        continue;
    end
    position = get_param(block, 'Position');
    if box(1) <= position(3) && box(3) >= position(1) ...
            && box(2) <= position(4) && box(4) >= position(2)
        clear = false;
        return;
    end
end
end

function [straightCount, routedCount] = straightenMainLines(system, connections)
% Keep existing line objects and their signal properties. Only edit a
% direct line if its endpoints are level and its corridor is clear.
straightCount = 0;
routedCount = 0;
blocks = localBlockPaths(find_system(system, 'SearchDepth', 1, 'Type', 'Block'), system);

for connection = connections
    if connection.outerPort == -1
        continue;
    end

    leftSide = strcmp(connection.side, 'left');
    if leftSide
        destination = connection.centerPort;
    else
        destination = connection.outerPort;
        if ~isempty(connection.middleBlock)
            destination = connection.middlePort;
        end
    end
    line = scalarHandle(destination, 'Line');
    if line == -1
        continue;
    end

    root = rootLine(line);
    source = scalarHandle(root, 'SrcPortHandle');
    if source == -1
        continue;
    end
    startPoint = get_param(source, 'Position');
    endPoint = get_param(destination, 'Position');
    points = get_param(line, 'Points');
    if startPoint(2) == endPoint(2) && startPoint(1) < endPoint(1) ...
            && ~isHorizontalPath(line, root, startPoint(2)) ...
            && line == root && isequal(destinationPorts(root), destination) ...
            && ~any(handleVector(root, 'LineChildren') > 0) ...
            && isClearHorizontal(blocks, source, destination, startPoint, endPoint)
        try
            set_param(line, 'Points', [startPoint; endPoint]);
        catch cause
            % Some releases expose Points as read-only. Keep the routed
            % connection and report it below instead of recreating it.
            if ~isequal(get_param(line, 'Points'), points)
                rethrow(cause);
            end
        end
    end

    if startPoint(2) == endPoint(2) && startPoint(1) < endPoint(1) ...
            && isHorizontalPath(line, root, startPoint(2))
        straightCount = straightCount + 1;
    else
        routedCount = routedCount + 1;
    end
end
end

function result = isHorizontalPath(line, root, y)
result = false;
while true
    points = get_param(line, 'Points');
    if isempty(points) || any(points(:, 2) ~= y) || any(diff(points(:, 1)) < 0)
        return;
    end
    if line == root
        result = true;
        return;
    end
    line = scalarHandle(line, 'LineParent');
end
end

function clearPath = isClearHorizontal(blocks, source, destination, first, last)
clearPath = true;
sourceBlock = portBlock(source);
destinationBlock = portBlock(destination);
for index = 1:numel(blocks)
    block = blocks{index};
    if strcmp(block, sourceBlock) || strcmp(block, destinationBlock)
        continue;
    end
    position = get_param(block, 'Position');
    if position(1) < last(1) && position(3) > first(1) ...
            && position(2) <= first(2) && position(4) >= first(2)
        clearPath = false;
        return;
    end
end
end

function moveBlockAtPort(block, port, left, targetPortY)
if isProtected(block)
    return;
end
position = get_param(block, 'Position');
portPosition = get_param(port, 'Position');
width = position(3) - position(1);
height = position(4) - position(2);
top = targetPortY - (portPosition(2) - position(2));
set_param(block, 'Position', [left, top, left + width, top + height]);
end

function nextY = nextRowBelow(connections, side, currentY)
nextY = [];
rows = [connections(strcmp({connections.side}, side)).centerY];
rows = rows(rows > currentY);
if ~isempty(rows)
    nextY = min(rows);
end
end

function snapshot = capturePositions(system, selectedBlocks)
snapshot.System = system;
snapshot.Blocks = struct('Path', {}, 'Position', {});
for index = 1:numel(selectedBlocks)
    block = selectedBlocks{index};
    snapshot.Blocks(end + 1) = struct('Path', block, ...
        'Position', get_param(block, 'Position'));
end
snapshot.Lines = [];
end

function block = portBlock(port)
block = '';
if isempty(port) || ~isnumeric(port) || ~isscalar(port) || port <= 0
    return;
end
block = getfullname(get_param(port, 'Parent'));
end

function root = rootLine(line)
root = line;
while true
    try
        parent = scalarHandle(root, 'LineParent');
    catch
        parent = -1;
    end
    if isempty(parent) || parent == -1
        break;
    end
    root = parent;
end
end

function ports = destinationPorts(root)
ports = handleVector(root, 'DstPortHandle');
ports = unique(ports(ports > 0));
ports = ports(:)';
end

function paths = localBlockPaths(raw, system)
if ischar(raw), raw = {raw}; elseif ~iscell(raw), raw = num2cell(raw); end
paths = {};
for k = 1:numel(raw)
    block = getfullname(raw{k});
    if ~strcmp(block, system) && strcmp(get_param(block, 'Parent'), system)
        paths{end+1} = block;
    end
end
paths = unique(paths, 'stable');
end

function yes = isProtected(block)
yes = ~isempty(block) && any(strcmp(get_param(block, 'BlockType'), {'SubSystem','ModelReference'}));
end

function values = handleVector(object, property)
values = flattenHandles(get_param(object, property));
end

function value = scalarHandle(object, property)
values = handleVector(object, property);
values = values(values > 0);
if isempty(values)
    value = -1;
elseif numel(values) == 1
    value = values(1);
else
    error('Makeup:AmbiguousHandle', 'Multiple handles for %s.', property);
end
end

function values = flattenHandles(raw)
values = [];
if iscell(raw)
    for k = 1:numel(raw)
        values = [values, flattenHandles(raw{k})];
    end
elseif isnumeric(raw)
    values = double(raw(:)');
elseif ~isempty(raw)
    error('Makeup:InvalidHandle', 'Unexpected handle data type: %s.', class(raw));
end
end

function port = firstPort(raw)
ports = flattenHandles(raw);
port = ports(1);
end