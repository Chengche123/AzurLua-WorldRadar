return [====[
local _NAV_LAD = CS.System.Environment.GetFolderPath(CS.System.Environment.SpecialFolder.LocalApplicationData)
local _NAV_STATE_DIR = _NAV_LAD .. "\\AzurChestRunner\\state"
rawset(_G, "__NAV_TELEM_OUT", _NAV_STATE_DIR .. "\\telemetry.json")
local U = CS.UnityEngine
local V3 = U.Vector3
local Phys = U.Physics
local QTI = U.QueryTriggerInteraction
local World = CS.Lens.Gameplay.Modules.Azur.AzurWorld
local File = CS.System.IO.File
local TMP = CS.TMPro
local UI = U.UI

local MAP_TF = {
    [100] = { ax = 3.90095238, bx = -42.910477, az = 3.90095238, bz = 171.641905 },
    [101] = { ax = 3.27680000, bx = -1966.080000, az = 3.27680000, bz = -1966.080000 },
    [200] = { ax = -5.85142857, bx = 117.028570, az = -5.85142855, bz = -13.396260 },
}

local function alive(o)
    if o == nil then return false end
    if type(o) ~= "userdata" then return true end
    local ok, isNull = pcall(function() return o:Equals(nil) end)
    return ok and (not isNull)
end

local function isActiveGo(o)
    if not alive(o) then return false end
    local ok, act = pcall(function()
        local go = o.gameObject or o
        return alive(go) and go.activeInHierarchy
    end)
    return ok and act
end

local function blocked(ox, oy, oz, tx, ty, tz)
    return Phys.Linecast(V3(ox, oy, oz), V3(tx, ty, tz), -1, QTI.Ignore)
end

local function ray_bucket(ox, oy, oz, dx, dy, dz)
    if blocked(ox, oy, oz, ox + dx*4.0, oy + dy*4.0, oz + dz*4.0) then return 3.0 end
    if blocked(ox, oy, oz, ox + dx*8.0, oy + dy*8.0, oz + dz*8.0) then return 7.0 end
    if blocked(ox, oy, oz, ox + dx*15.0, oy + dy*15.0, oz + dz*15.0) then return 14.0 end
    return 35.0
end

-- ============================================================================
-- 3D Voxel Find-Sky / Point Pathfinder (v1.2.2)
-- Supports:
--   mode="sky"   : BFS from start (player under roof OR chest inside cave) to open sky
--   mode="point" : Weighted A* from start to target (e.g. ground-only stairs/buildings)
-- Incremental per-tick expansion (up to 90 nodes/tick) -> zero FPS stutter.
-- ============================================================================
local _NAV_REQ_PATH = _NAV_STATE_DIR .. "\\nav_req.txt"
local _NAV_RES_PATH = _NAV_STATE_DIR .. "\\nav_res.json"
local navLastReqId = ""
local navJob = nil
local navPollTick = 0

local function navIsSkyOpen(x, y, z, skyH)
    if blocked(x, y, z, x, y + skyH, z) then return false end
    local okCnt = 0
    local offs = {{1.8, 0}, {-1.8, 0}, {0, 1.8}, {0, -1.8}}
    for i = 1, 4 do
        local ox, oz = offs[i][1], offs[i][2]
        if (not blocked(x, y, z, x + ox, y, z + oz)) and (not blocked(x + ox, y, z + oz, x + ox, y + skyH, z + oz)) then
            okCnt = okCnt + 1
            if okCnt >= 2 then return true end
        end
    end
    return false
end

local function navHasClearance(x, y, z, r)
    if blocked(x - r, y, z, x + r, y, z) then return false end
    if blocked(x, y, z - r, x, y, z + r) then return false end
    return true
end

local function navFindFloorY(x, refFloorY, z)
    local topY = refFloorY + 1.55
    local botY = refFloorY - 2.00
    if not blocked(x, topY, z, x, botY, z) then return nil end
    local hi, lo = topY, botY
    for _ = 1, 5 do
        local mid = (hi + lo) * 0.5
        if blocked(x, hi, z, x, mid, z) then
            lo = mid
        else
            hi = mid
        end
    end
    local fy = (hi + lo) * 0.5
    if fy > refFloorY + 1.45 or fy < refFloorY - 1.85 then return nil end
    if blocked(x, fy + 0.35, z, x, fy + 1.45, z) then return nil end
    return fy
end

local function navCanStep(ax, ay, az, bx, by, bz, groundOnly)
    if blocked(ax, ay, az, bx, by, bz) then return false end
    if groundOnly then
        if not blocked(bx, by, bz, bx, by - 3.2, bz) then return false end
        if blocked(ax, ay + 0.7, az, bx, by + 0.7, bz) then return false end
        return true
    else
        if blocked(ax, ay + 0.8, az, bx, by + 0.8, bz) then return false end
        if not navHasClearance(bx, by, bz, 0.85) then return false end
        return true
    end
end

local function navWriteResult(reqId, status, mode, nodes, pts)
    local pParts = {}
    if pts then
        for i = 1, #pts do
            local p = pts[i]
            pParts[#pParts + 1] = string.format("[%.2f,%.2f,%.2f]", p[1], p[2], p[3])
        end
    end
    local js = string.format(
        '{"reqId":"%s","status":"%s","mode":"%s","nodes":%d,"pts":[%s]}',
        tostring(reqId), tostring(status), tostring(mode), tonumber(nodes) or 0, table.concat(pParts, ",")
    )
    pcall(function() File.WriteAllText(_NAV_RES_PATH, js) end)
end

local function navSimplifyPath(rawPts, groundOnly)
    if #rawPts <= 2 then return rawPts end
    local out = { rawPts[1] }
    local i = 1
    while i < #rawPts do
        local bestJ = i + 1
        local a = rawPts[i]
        for j = #rawPts, i + 2, -1 do
            local b = rawPts[j]
            local dx, dy, dz = b[1] - a[1], b[2] - a[2], b[3] - a[3]
            local d = math.sqrt(dx*dx + dy*dy + dz*dz)
            if d <= 32.0 then
                local clear = (not blocked(a[1], a[2], a[3], b[1], b[2], b[3]))
                if clear and (not groundOnly) then
                    clear = (not blocked(a[1], a[2] + 0.8, a[3], b[1], b[2] + 0.8, b[3]))
                end
                if clear and groundOnly then
                    -- Ensure straight ground shortcut stays on continuous walkable floor without cutting across ledges/railings
                    if d > 10.0 or math.abs(dy) > 1.2 then
                        clear = false
                    else
                        local steps = math.max(2, math.ceil(d / 2.0))
                        local prevFy = a[2] - 1.1
                        for s = 1, steps - 1 do
                            local frac = s / steps
                            local mx = a[1] + dx * frac
                            local mz = a[3] + dz * frac
                            local mfy = navFindFloorY(mx, prevFy, mz)
                            if (not mfy) or math.abs(mfy - prevFy) > 0.85 then
                                clear = false
                                break
                            end
                            prevFy = mfy
                        end
                        if clear then
                            if blocked(a[1], a[2] - 0.55, a[3], b[1], b[2] - 0.55, b[3]) then clear = false end
                            if clear and blocked(a[1], a[2] + 0.35, a[3], b[1], b[2] + 0.35, b[3]) then clear = false end
                        end
                    end
                end
                if clear then
                    bestJ = j
                    break
                end
            end
        end
        out[#out + 1] = rawPts[bestJ]
        i = bestJ
    end
    return out
end

local function navHeapPush(h, node)
    h[#h + 1] = node
    local i = #h
    while i > 1 do
        local p = math.floor(i / 2)
        if h[p].f <= h[i].f then break end
        h[p], h[i] = h[i], h[p]
        i = p
    end
end

local function navHeapPop(h)
    local n = #h
    if n == 0 then return nil end
    local top = h[1]
    h[1] = h[n]
    h[n] = nil
    n = n - 1
    local i = 1
    while true do
        local l, r = i * 2, i * 2 + 1
        local sm = i
        if l <= n and h[l].f < h[sm].f then sm = l end
        if r <= n and h[r].f < h[sm].f then sm = r end
        if sm == i then break end
        h[i], h[sm] = h[sm], h[i]
        i = sm
    end
    return top
end

local NAV_DIRS_FLY = {
    {1,0,0}, {-1,0,0}, {0,0,1}, {0,0,-1},
    {1,0,1}, {1,0,-1}, {-1,0,1}, {-1,0,-1},
    {0,1,0}, {1,1,0}, {-1,1,0}, {0,1,1}, {0,1,-1},
    {0,-1,0}, {1,-1,0}, {-1,-1,0}, {0,-1,1}, {0,-1,-1},
}

local NAV_DIRS_GND = {
    {1,0,0}, {-1,0,0}, {0,0,1}, {0,0,-1},
    {1,0,1}, {1,0,-1}, {-1,0,1}, {-1,0,-1},
}

local function navStartJob(reqId, mode, sx, sy, sz, tx, ty, tz, step, maxNodes, skyH, groundOnly)
    if mode == "pocket" then
        -- v1.3.0: Time-sliced radial open-sky pocket entrance scan (avoids single-frame raycast spike)
        local cands = {}
        local radii = {4.5, 6.5, 9.0, 12.5}
        for _, r in ipairs(radii) do
            for deg = 0, 340, 20 do
                cands[#cands + 1] = { r = r, deg = deg }
            end
        end
        navJob = {
            reqId = reqId, mode = "pocket",
            sx = sx, sy = sy, sz = sz, skyH = skyH,
            cands = cands, idx = 1, scanned = 0,
            bestPt = nil, bestScore = 1e9,
        }
        return
    end
    if mode == "sky" and navIsSkyOpen(sx, sy, sz, skyH) then
        navWriteResult(reqId, "already_sky", mode, 0, {{sx, sy, sz}})
        navJob = nil
        return
    end
    -- Seed slightly offset if start hugs a chest/wall
    local seedX, seedY, seedZ = sx, sy, sz
    local startFloor = sy - 1.1
    local targetFloor = ty - 1.1
    if groundOnly then
        startFloor = navFindFloorY(sx, sy - 1.1, sz) or (sy - 1.1)
        targetFloor = navFindFloorY(tx, ty - 1.1, tz) or (ty - 1.1)
        seedY = startFloor + 1.1
    elseif not navHasClearance(seedX, seedY, seedZ, 0.7) then
        local cands = {{0, 1.2, 0}, {1.4, 0.6, 0}, {-1.4, 0.6, 0}, {0, 0.6, 1.4}, {0, 0.6, -1.4}, {0, 2.2, 0}}
        for i = 1, #cands do
            local cx, cy, cz = sx + cands[i][1], sy + cands[i][2], sz + cands[i][3]
            if (not blocked(sx, sy, sz, cx, cy, cz)) and navHasClearance(cx, cy, cz, 0.7) then
                seedX, seedY, seedZ = cx, cy, cz
                break
            end
        end
    end
    local job = {
        reqId = reqId, mode = mode,
        sx = sx, sy = sy, sz = sz,
        seedX = seedX, seedY = seedY, seedZ = seedZ,
        tx = tx, ty = ty, tz = tz,
        targetFloor = targetFloor,
        step = step, maxNodes = maxNodes, skyH = skyH,
        groundOnly = groundOnly,
        visited = {},
        expanded = 0,
        q = {}, qHead = 1, qTail = 0,
        heap = {},
    }
    local rootIy = groundOnly and math.floor(startFloor / 1.8 + 0.5) or 0
    local root = { ix = 0, iy = rootIy, iz = 0, x = seedX, y = seedY, z = seedZ, floorY = startFloor, g = 0, f = 0, parent = nil }
    job.visited["0," .. rootIy .. ",0"] = true
    if mode == "point" then
        local dx, dy, dz = tx - seedX, ty - seedY, tz - seedZ
        root.f = math.sqrt(dx*dx + dy*dy + dz*dz) * 1.35
        navHeapPush(job.heap, root)
    else
        job.qTail = 1
        job.q[1] = root
    end
    navJob = job
end

local function navStepJob()
    navPollTick = navPollTick + 1
    if navPollTick >= 2 then
        navPollTick = 0
        pcall(function()
            if File.Exists(_NAV_REQ_PATH) then
                local s = File.ReadAllText(_NAV_REQ_PATH)
                if s and s ~= "" then
                    local parts = {}
                    for tok in s:gmatch("[^,]+") do parts[#parts + 1] = tok end
                    local rid = parts[1] or ""
                    if rid ~= "" and rid ~= navLastReqId then
                        navLastReqId = rid
                        local mode = parts[2] or "sky"
                        local sx, sy, sz = tonumber(parts[3]), tonumber(parts[4]), tonumber(parts[5])
                        local tx, ty, tz = tonumber(parts[6]) or 0, tonumber(parts[7]) or 0, tonumber(parts[8]) or 0
                        local step = math.max(1.2, math.min(6.0, tonumber(parts[9]) or 3.5))
                        local maxN = math.max(80, math.min(3500, tonumber(parts[10]) or 800))
                        local skyH = math.max(20.0, math.min(90.0, tonumber(parts[11]) or 55.0))
                        local gnd = (tonumber(parts[12]) or 0) ~= 0
                        if sx and sy and sz then
                            navStartJob(rid, mode, sx, sy, sz, tx, ty, tz, step, maxN, skyH, gnd)
                        end
                    end
                end
            end
        end)
    end
    if not navJob then return end
    local job = navJob
    if job.mode == "pocket" then
        local budget = 12
        local doneRing = false
        while budget > 0 and job.idx <= #job.cands do
            local c = job.cands[job.idx]
            job.idx = job.idx + 1
            job.scanned = job.scanned + 1
            budget = budget - 1
            local rad = math.rad(c.deg)
            local px = job.sx + c.r * math.sin(rad)
            local pz = job.sz + c.r * math.cos(rad)
            local fy = navFindFloorY(px, job.sy - 1.1, pz)
            if fy and fy >= (job.sy - 5.5) and fy <= (job.sy + 2.5) then
                local py = fy + 1.4
                if navIsSkyOpen(px, py, pz, job.skyH) and navHasClearance(px, py, pz, 0.7) then
                    local direct = not blocked(px, py, pz, job.sx, job.sy, job.sz)
                    local score = c.r + math.abs(py - job.sy) * 0.8 + (direct and 0 or 6.0)
                    if score < job.bestScore then
                        job.bestScore = score
                        job.bestPt = {px, py + 0.8, pz}
                    end
                end
            end
            local nxt = job.cands[job.idx]
            if (not nxt or nxt.r > c.r) and job.bestPt and job.bestScore <= c.r + 3.0 then
                doneRing = true
                break
            end
        end
        if doneRing or job.idx > #job.cands then
            if job.bestPt then
                navWriteResult(job.reqId, "ok", "pocket", job.scanned, {{job.sx, job.sy, job.sz}, job.bestPt})
            else
                navWriteResult(job.reqId, "failed", "pocket", job.scanned, {})
            end
            navJob = nil
        end
        return
    end
    local dirs = job.groundOnly and NAV_DIRS_GND or NAV_DIRS_FLY
    local budget = 90
    local foundNode = nil
    while budget > 0 and job.expanded < job.maxNodes do
        local cur = nil
        if job.mode == "point" then
            cur = navHeapPop(job.heap)
        else
            if job.qHead <= job.qTail then
                cur = job.q[job.qHead]
                job.q[job.qHead] = nil
                job.qHead = job.qHead + 1
            end
        end
        if not cur then break end
        budget = budget - 1
        job.expanded = job.expanded + 1

        if job.mode == "sky" then
            if job.expanded > 1 and navIsSkyOpen(cur.x, cur.y, cur.z, job.skyH) then
                foundNode = cur
                break
            end
        elseif job.mode == "point" then
            local dx, dy, dz = job.tx - cur.x, job.ty - cur.y, job.tz - cur.z
            local d = math.sqrt(dx*dx + dy*dy + dz*dz)
            if job.groundOnly then
                local dh = math.sqrt(dx*dx + dz*dz)
                if dh <= job.step * 1.6 and math.abs(cur.floorY - job.targetFloor) <= 1.25 and (not blocked(cur.x, cur.floorY + 0.65, cur.z, job.tx, job.targetFloor + 0.65, job.tz)) then
                    foundNode = cur
                    break
                end
            else
                if d <= job.step * 1.5 and (not blocked(cur.x, cur.y, cur.z, job.tx, job.ty, job.tz)) then
                    foundNode = cur
                    break
                end
            end
        end

        for i = 1, #dirs do
            local d = dirs[i]
            if job.groundOnly then
                local nix, niz = cur.ix + d[1], cur.iz + d[3]
                local nx = job.seedX + nix * job.step
                local nz = job.seedZ + niz * job.step
                local fy = navFindFloorY(nx, cur.floorY, nz)
                if fy then
                    local hd = job.step * ((d[1] ~= 0 and d[3] ~= 0) and 1.4142 or 1.0)
                    local dfy = fy - cur.floorY
                    -- Symmetric walkable stair slope (up to ~43.5 deg) so reverse-search paths are always climbable
                    if math.abs(dfy) <= hd * 0.95 then
                        local niy = math.floor(fy / 1.8 + 0.5)
                        local key = nix .. "," .. niy .. "," .. niz
                        if not job.visited[key] then
                            local mfy = navFindFloorY((cur.x + nx) * 0.5, (cur.floorY + fy) * 0.5, (cur.z + nz) * 0.5)
                            if mfy and math.abs(mfy - cur.floorY) <= 1.05 and math.abs(fy - mfy) <= 1.05 then
                                if (not blocked(cur.x, cur.floorY + 0.55, cur.z, nx, fy + 0.55, nz)) and (not blocked(cur.x, cur.floorY + 1.35, cur.z, nx, fy + 1.35, nz)) then
                                    job.visited[key] = true
                                    local stepLen = math.sqrt(hd * hd + dfy * dfy)
                                    local nxt = {
                                        ix = nix, iy = niy, iz = niz,
                                        x = nx, y = fy + 1.1, z = nz, floorY = fy,
                                        g = cur.g + stepLen, f = 0, parent = cur,
                                    }
                                    if job.mode == "point" then
                                        local hx, hy, hz = job.tx - nx, (job.targetFloor - fy) * 1.5, job.tz - nz
                                        nxt.f = nxt.g + math.sqrt(hx*hx + hy*hy + hz*hz) * 1.25
                                        navHeapPush(job.heap, nxt)
                                    else
                                        job.qTail = job.qTail + 1
                                        job.q[job.qTail] = nxt
                                    end
                                end
                            end
                        end
                    end
                end
            else
                local nix, niy, niz = cur.ix + d[1], cur.iy + d[2], cur.iz + d[3]
                local key = nix .. "," .. niy .. "," .. niz
                if not job.visited[key] then
                    local nx = job.seedX + nix * job.step
                    local ny = job.seedY + niy * job.step
                    local nz = job.seedZ + niz * job.step
                    if navCanStep(cur.x, cur.y, cur.z, nx, ny, nz, false) then
                        job.visited[key] = true
                        local stepLen = job.step * math.sqrt(d[1]*d[1] + d[2]*d[2] + d[3]*d[3])
                        local nxt = {
                            ix = nix, iy = niy, iz = niz,
                            x = nx, y = ny, z = nz,
                            g = cur.g + stepLen, f = 0, parent = cur,
                        }
                        if job.mode == "point" then
                            local hx, hy, hz = job.tx - nx, job.ty - ny, job.tz - nz
                            nxt.f = nxt.g + math.sqrt(hx*hx + hy*hy + hz*hz) * 1.35
                            navHeapPush(job.heap, nxt)
                        else
                            job.qTail = job.qTail + 1
                            job.q[job.qTail] = nxt
                        end
                    end
                end
            end
        end
    end

    if foundNode then
        local rev = {}
        local p = foundNode
        while p do
            rev[#rev + 1] = { p.x, p.y, p.z }
            p = p.parent
        end
        local rawPts = {}
        rawPts[1] = { job.sx, job.sy, job.sz }
        for i = #rev, 1, -1 do
            rawPts[#rawPts + 1] = rev[i]
        end
        if job.mode == "sky" then
            -- Add clean sky anchor above cave mouth so mount exits/enters with vertical margin
            local lastP = rawPts[#rawPts]
            rawPts[#rawPts + 1] = { lastP[1], lastP[2] + 12.0, lastP[3] }
        elseif job.mode == "point" then
            rawPts[#rawPts + 1] = { job.tx, job.ty, job.tz }
        end
        local simp = navSimplifyPath(rawPts, job.groundOnly)
        navWriteResult(job.reqId, "ok", job.mode, job.expanded, simp)
        navJob = nil
    else
        local empty
        if job.mode == "point" then
            empty = (#job.heap == 0)
        else
            empty = (job.qHead > job.qTail)
        end
        if empty or job.expanded >= job.maxNodes then
            navWriteResult(job.reqId, "failed", job.mode, job.expanded, {})
            navJob = nil
        end
    end
end

local lastTargetStr = ""
local gx, gy, gz = nil, nil, nil
local tpX, tpZ = nil, nil
local tpName = ""
local tpWid = nil
local targetPoll = 0
local cachedBigRt = nil

local function cleanText(s)
    if not s then return "" end
    s = tostring(s):gsub("<[^>]+>", ""):gsub("%s+", "")
    return s
end

local function jsonEsc(s)
    if not s then return "" end
    return tostring(s):gsub('\\', '\\\\'):gsub('"', '\\"'):gsub('\r', ''):gsub('\n', ' ')
end

local function findBigMapInfo(wid)
    local open, sw, sh = false, U.Screen.width, U.Screen.height
    local tsx, tsy, bsx, bsy, popx, popy = -1, -1, -1, -1, -1, -1
    local bmTitle, wbx, wby, wmOpen, domainsJson = "", -1, -1, false, "[]"
    pcall(function()
        local bigRt = nil
        local pageGo = nil

        -- 1. Standalone check via C_UIMgr (works even without world.radar.beta)
        pcall(function()
            if C_UIMgr and C_UIMgr.GetPage then
                for _, pname in ipairs({"pageBigMap"}) do
                    local p = C_UIMgr.GetPage(pname)
                    if p and isActiveGo(p.gameObject) then
                        pageGo = p.gameObject
                        break
                    end
                end
            end
        end)

        -- 2. Reuse cachedBigRt only if still alive & active; clear immediately if destroyed!
        if cachedBigRt ~= nil then
            if isActiveGo(cachedBigRt) then
                bigRt = cachedBigRt
            elseif not alive(cachedBigRt) then
                cachedBigRt = nil
            end
        end

        -- 3. Fallback: world.radar.beta state.mapContainers
        if not alive(bigRt) then
            pcall(function()
                local radar = rawget(_G, "__AZURLUA_WORLD_RADAR_BETA")
                if radar and radar.mapContainers then
                    for _, c in pairs(radar.mapContainers) do
                        if c.kind == "bigmap" and isActiveGo(c.imgMapRt) then
                            bigRt = c.imgMapRt
                            cachedBigRt = bigRt
                            break
                        end
                    end
                end
            end)
        end

        -- 4. Fallback: find imgMap directly under active pageGo
        if not alive(bigRt) and alive(pageGo) then
            pcall(function()
                local rts = pageGo:GetComponentsInChildren(typeof(U.RectTransform), true)
                if rts then
                    local fallbackRt = nil
                    for i = 0, rts.Length - 1 do
                        local rt = rts[i]
                        if isActiveGo(rt) then
                            local sd = rt.sizeDelta
                            if rt.gameObject.name == "imgMap" and sd.x >= 512 and sd.y >= 512 then
                                bigRt = rt
                                cachedBigRt = rt
                                break
                            elseif not fallbackRt and sd.x >= 1024 and sd.y >= 1024 then
                                fallbackRt = rt
                            end
                        end
                    end
                    if not alive(bigRt) and alive(fallbackRt) then
                        bigRt = fallbackRt
                        cachedBigRt = fallbackRt
                    end
                end
            end)
        end

        local mapCam = nil
        if alive(bigRt) then
        open = true

        local okC, cv = pcall(function() return bigRt:GetComponentInParent(typeof(U.Canvas)) end)
        if okC and alive(cv) and cv.renderMode ~= U.RenderMode.ScreenSpaceOverlay then
            mapCam = cv.worldCamera
            if not alive(mapCam) and alive(cv.rootCanvas) then
                mapCam = cv.rootCanvas.worldCamera
            end
        end

        -- Project requested teleporter world (tpX, tpZ) -> exact Unity screen coords -> Windows top-left pixels
        local tf = MAP_TF[tpWid or wid]
        if tf and tpX and tpZ then
            local mx = tf.ax * tpX + tf.bx
            local my = tf.az * tpZ + tf.bz
            local wp = bigRt:TransformPoint(V3(mx, my, 0))
            local sp = U.RectTransformUtility.WorldToScreenPoint(mapCam, wp)
            tsx, tsy = sp.x, sh - sp.y
        end

        -- Find active "传送" button OR multi-icon overlap popup row for this teleporter on pageGo/rootCanvas
        local scanRoot = alive(pageGo) and pageGo or (okC and alive(cv) and (alive(cv.rootCanvas) and cv.rootCanvas.gameObject or cv.gameObject) or nil)
        if alive(scanRoot) then
            local function isPopupTpMatch(t, txt)
                if txt == "" or txt == "传送" or txt == "前往传送" then return false end
                -- Never match static map icon labels living inside the scrollable map canvas (bigRt)
                if alive(bigRt) and t.transform:IsChildOf(bigRt) then return false end
                local matched = false
                if tpName ~= "" and txt:find(tpName, 1, true) then
                    matched = true
                elseif txt:find("传送点", 1, true) or txt:find("传送锚点", 1, true) or txt:find("星脉", 1, true) then
                    matched = true
                end
                if not matched then return false end
                -- Exclude static map labels: popup list entries have a Button/Toggle/Selectable ancestor or item/cell parent
                local okBtn, hasBtn = pcall(function()
                    if UI and UI.Selectable and alive(t:GetComponentInParent(typeof(UI.Selectable))) then return true end
                    local p = t.transform
                    for _ = 1, 4 do
                        if not alive(p) then break end
                        local nm = tostring(p.name):lower()
                        if nm:find("btn") or nm:find("cell") or nm:find("item") or nm:find("list") or nm:find("pop") or nm:find("select") then
                            return true
                        end
                        p = p.parent
                    end
                    return false
                end)
                return okBtn and hasBtn
            end
            local function scanTexts(compType)
                local arr = scanRoot:GetComponentsInChildren(typeof(compType), false)
                if not arr then return end
                for i = 0, arr.Length - 1 do
                    local t = arr[i]
                    if alive(t) and t.gameObject.activeInHierarchy then
                        local txt = cleanText(t.text)
                        if bsx < 0 and (txt == "传送" or txt == "前往传送") then
                            local sp = U.RectTransformUtility.WorldToScreenPoint(mapCam, t.rectTransform.position)
                            if sp.x > 10 and sp.x < sw - 10 and sp.y > 10 and sp.y < sh - 10 then
                                bsx, bsy = sp.x, sh - sp.y
                            end
                        elseif popx < 0 and isPopupTpMatch(t, txt) then
                            local sp = U.RectTransformUtility.WorldToScreenPoint(mapCam, t.rectTransform.position)
                            if sp.x > 40 and sp.x < sw - 40 and sp.y > 40 and sp.y < sh - 40 then
                                popx, popy = sp.x, sh - sp.y
                            end
                        end
                    end
                end
            end
            scanTexts(TMP.TMP_Text)
            if bsx < 0 and popx < 0 and UI and UI.Text then
                scanTexts(UI.Text)
            end
            if bsx > 0 then popx, popy = -1, -1 end

            -- Read current displayed map title & '世界地图' button center (for automatic cross-map switching)
            pcall(function()
                if alive(pageGo) then
                    local tTr = pageGo.transform:Find("Board/Layer3/title/txt")
                    if alive(tTr) then
                        local tComp = tTr:GetComponent(typeof(TMP.TMP_Text))
                        if alive(tComp) and tComp.text then bmTitle = cleanText(tComp.text) end
                    end
                    local wbTr = pageGo.transform:Find("Board/Layer3/bottomRight/btn_upper")
                    if alive(wbTr) and wbTr.gameObject.activeInHierarchy then
                        local rt = wbTr:GetComponent(typeof(U.RectTransform))
                        if alive(rt) then
                            local c = rt.rect.center
                            local wp = rt:TransformPoint(V3(c.x, c.y, 0))
                            local sp = U.RectTransformUtility.WorldToScreenPoint(mapCam, wp)
                            wbx, wby = sp.x, sh - sp.y
                        end
                    end
                end
            end)
        end
        end -- end if alive(bigRt)

        -- Check if pageWorldAreaMap (World Map domain selector) is currently open
        pcall(function()
            local wmGo = nil
            pcall(function()
                if C_UIMgr and C_UIMgr.GetPage then
                    local p = C_UIMgr.GetPage("pageWorldAreaMap")
                    if p and isActiveGo(p.gameObject) then wmGo = p.gameObject end
                end
            end)
            if not alive(wmGo) then
                wmGo = U.GameObject.Find("pageWorldAreaMap") or U.GameObject.Find("pageWorldAreaMap(Clone)")
            end
            if alive(wmGo) and wmGo.activeInHierarchy then
                wmOpen = true
                local wmCam = mapCam
                local okWc, wcv = pcall(function() return wmGo:GetComponentInParent(typeof(U.Canvas)) end)
                if okWc and alive(wcv) then
                    if wcv.renderMode == U.RenderMode.ScreenSpaceOverlay then wmCam = nil
                    else wmCam = wcv.worldCamera or (alive(wcv.rootCanvas) and wcv.rootCanvas.worldCamera or mapCam) end
                end
                local dParts = {}
                local seen = {}
                local function addDomain(tr)
                    if not (alive(tr) and tr.gameObject.activeInHierarchy) then return end
                    local t = tr:GetComponentInChildren(typeof(TMP.TMP_Text), false)
                    if alive(t) and t.text then
                        local nm = cleanText(t.text)
                        if nm ~= "" and not seen[nm] then
                            local rt = tr:GetComponent(typeof(U.RectTransform))
                            if alive(rt) then
                                local c = rt.rect.center
                                local wp = rt:TransformPoint(V3(c.x, c.y, 0))
                                local sp = U.RectTransformUtility.WorldToScreenPoint(wmCam, wp)
                                seen[nm] = true
                                dParts[#dParts+1] = string.format('{"n":"%s","x":%.1f,"y":%.1f}', jsonEsc(nm), sp.x, sh - sp.y)
                            end
                        end
                    end
                end
                local dl = wmGo.transform:Find("board/mask/module/moduleWorldMap/moduleMapBg/map/mask/bg/domain_list")
                if alive(dl) then
                    for i = 0, dl.childCount - 1 do
                        addDomain(dl:GetChild(i))
                    end
                end
                if #dParts == 0 then
                    local sels = wmGo:GetComponentsInChildren(typeof(UI.Selectable), false)
                    if sels then
                        for i = 0, sels.Length - 1 do
                            local s = sels[i]
                            if alive(s) then addDomain(s.transform) end
                        end
                    end
                end
                if #dParts == 0 then
                    local tmps = wmGo:GetComponentsInChildren(typeof(TMP.TMP_Text), false)
                    if tmps then
                        for i = 0, tmps.Length - 1 do
                            local t = tmps[i]
                            if alive(t) and t.gameObject.activeInHierarchy and t.text then
                                local nm = cleanText(t.text)
                                if (nm:find("新芽山谷", 1, true) or nm:find("弗利斯城邦", 1, true) or nm:find("夏露露村", 1, true)) and not seen[nm] then
                                    local rt = t:GetComponent(typeof(U.RectTransform))
                                    if alive(rt) then
                                        local c = rt.rect.center
                                        local wp = rt:TransformPoint(V3(c.x, c.y, 0))
                                        local sp = U.RectTransformUtility.WorldToScreenPoint(wmCam, wp)
                                        seen[nm] = true
                                        dParts[#dParts+1] = string.format('{"n":"%s","x":%.1f,"y":%.1f}', jsonEsc(nm), sp.x, sh - sp.y)
                                    end
                                end
                            end
                        end
                    end
                end
                domainsJson = "[" .. table.concat(dParts, ",") .. "]"
            end
        end)
    end)
    return open, sw, sh, tsx, tsy, bsx, bsy, popx, popy, bmTitle, wbx, wby, wmOpen, domainsJson
end



local cachedInteractRoot = nil
local interactFindTick = 0

local function readInteractiveInfo()
    local items = {}
    local selText = ""
    pcall(function()
        if not alive(cachedInteractRoot) then
            cachedInteractRoot = nil
            interactFindTick = interactFindTick + 1
            if interactFindTick >= 5 then
                interactFindTick = 0
                local go = U.GameObject.Find("interactive")
                if alive(go) then cachedInteractRoot = go end
            end
        end
        if not alive(cachedInteractRoot) or not cachedInteractRoot.activeInHierarchy then return end
        local content = cachedInteractRoot.transform:Find("contentNode")
        local rootTr = alive(content) and content or cachedInteractRoot.transform
        if not rootTr.gameObject.activeInHierarchy then return end

        -- Collect each active interactive label (1 per row) and find its own row container to check selection state
        local labelNodes = {}
        local function gatherLabels(compType)
            local arr = rootTr.gameObject:GetComponentsInChildren(typeof(compType), false)
            if not arr then return end
            for ti = 0, arr.Length - 1 do
                local t = arr[ti]
                if alive(t) and t.gameObject.activeInHierarchy then
                    local ct = cleanText(t.text)
                    if ct ~= "" and ct ~= "F" and ct ~= "f" and ct ~= "滚轮切换" then
                        labelNodes[#labelNodes+1] = { comp = t, text = ct, tr = t.transform }
                    end
                end
            end
        end
        gatherLabels(TMP.TMP_Text)
        if #labelNodes == 0 and UI and UI.Text then
            gatherLabels(UI.Text)
        end

        -- For each label, walk up to the highest ancestor under rootTr that does NOT contain any other label
        local function containsOtherLabel(anc, selfIdx)
            for j = 1, #labelNodes do
                if j ~= selfIdx and labelNodes[j].tr:IsChildOf(anc) then
                    return true
                end
            end
            return false
        end

        for i = 1, #labelNodes do
            local ln = labelNodes[i]
            local rowTr = ln.tr
            local isSel = nil
            local p = ln.tr.parent
            while alive(p) and p ~= rootTr and p ~= cachedInteractRoot.transform do
                local pn = tostring(p.name):lower()
                if isSel == nil then
                    if pn == "select" then
                        isSel = true
                    elseif pn == "unselect" then
                        isSel = false
                    end
                end
                if containsOtherLabel(p, i) then break end
                rowTr = p
                p = p.parent
            end
            if isSel == nil then
                isSel = false
                local selTr = rowTr:Find("toggle_select/select") or rowTr:Find("select")
                if alive(selTr) and selTr.gameObject.activeInHierarchy then
                    isSel = true
                end
            end
            items[#items+1] = { text = ln.text, sel = isSel }
            if isSel and selText == "" then selText = ln.text end
        end
        if selText == "" and #items == 1 then selText = items[1].text end
    end)
    local parts = {}
    for _, it in ipairs(items) do
        parts[#parts+1] = string.format('{"t":"%s","s":%s}', jsonEsc(it.text), it.sel and "true" or "false")
    end
    return string.format('{"count":%d,"selected":"%s","items":[%s]}', #items, jsonEsc(selText), table.concat(parts, ","))
end

local lastChestExportTick = 999
local lastChestExportWid = -1
local function maybeExportLiveChests(wid)
    lastChestExportTick = lastChestExportTick + 1
    if wid ~= lastChestExportWid or lastChestExportTick >= 5 then
        lastChestExportTick = 0
        lastChestExportWid = wid
        pcall(function()
            local mr = rawget(_G, "__AZURLUA_WORLD_RADAR_BETA")
            if not (mr and mr.worldItems) then return end
            local rows = {}
            local eggRows = {}
            local filteredSet = {}
            if mr.filteredItems then
                for _, fit in ipairs(mr.filteredItems) do
                    if fit.id ~= nil then
                        filteredSet[tostring(fit.id)] = true
                    end
                end
            end
            for _, it in ipairs(mr.worldItems) do
                if it.cat == "chest_daily" or it.cat == "chest_mimic" then
                    rows[#rows+1] = string.format(
                        '{"id":%s,"map":%s,"cat":"%s","sp":%s,"x":%.2f,"y":%.2f,"z":%.2f}',
                        tostring(it.id or 0), tostring(it.map or wid), tostring(it.cat),
                        tostring(it.spawner or 0), it.x or 0, it.y or 0, it.z or 0
                    )
                elseif it.kind == "dyn_egg" or it.kind == "fixed_egg" then
                    local en = filteredSet[tostring(it.id or 0)] and "true" or "false"
                    eggRows[#eggRows+1] = string.format(
                        '{"id":"%s","map":%s,"kind":"%s","cat":"%s","name":"%s","en":%s,"x":%.2f,"y":%.2f,"z":%.2f}',
                        jsonEsc(tostring(it.id or 0)), tostring(it.map or wid),
                        jsonEsc(tostring(it.kind or "")), jsonEsc(tostring(it.cat or "")),
                        jsonEsc(tostring(it.name or "")), en, it.x or 0, it.y or 0, it.z or 0
                    )
                end
            end
            local meta = string.format(
                '"src":"world_radar_beta","total":%d,"dailyCount":%d,"mimicCount":%d,"dynEggCount":%d',
                #mr.worldItems, tonumber(mr.dailyChestCount) or 0,
                tonumber(mr.mimicCount) or 0, tonumber(mr.dynEggCount) or 0
            )
            File.WriteAllText(_NAV_STATE_DIR .. "\\live_daily_chests.json", '{"worldId":' .. tostring(wid) .. ',' .. meta .. ',"items":[' .. table.concat(rows, ",") .. ']}')
            File.WriteAllText(_NAV_STATE_DIR .. "\\live_eggs.json", '{"worldId":' .. tostring(wid) .. ',' .. meta .. ',"items":[' .. table.concat(eggRows, ",") .. ']}')
        end)
    end
end


local cachedMountWheel = nil
local mountWheelTick = 0

local function readMountInfo(sw, sh)
    local eqSlot = 0
    local wheelOpen = false
    local satiety = -1
    local slotParts = {}
    pcall(function()
        if L_MountStore and L_MountStore.getEquipMountId and L_MountStore.getMountMap then
            local eqId = L_MountStore:getEquipMountId()
            local mmap = L_MountStore:getMountMap()
            if eqId and mmap then
                for k, v in pairs(mmap) do
                    if v == eqId then
                        eqSlot = tonumber(k) or 0
                        break
                    end
                end
            end
            -- v1.3.0: Best-effort read of active mount satiety (returns -1 if API absent)
            if eqId and L_PetStore and L_PetStore.getPetItem then
                local okP, pet = pcall(function() return L_PetStore:getPetItem(eqId) end)
                if okP and pet then
                    local okS, sv = pcall(function()
                        if pet.getSatiety then return pet:getSatiety() end
                        if pet.satiety ~= nil then return pet.satiety end
                        return nil
                    end)
                    if okS and type(sv) == "number" then satiety = sv end
                end
            end
        end
        if not alive(cachedMountWheel) then
            cachedMountWheel = nil
            mountWheelTick = mountWheelTick + 1
            if mountWheelTick >= 3 or U.Cursor.visible then
                mountWheelTick = 0
                local go = U.GameObject.Find("pageMountRoulette")
                if alive(go) then cachedMountWheel = go end
            end
        end
        if alive(cachedMountWheel) and cachedMountWheel.activeInHierarchy then
            wheelOpen = true
            local pr = cachedMountWheel.transform:Find("board/moduleCommonRoulette/petRoulette")
            if alive(pr) then
                local cv = cachedMountWheel:GetComponentInParent(typeof(U.Canvas))
                if not alive(cv) then cv = cachedMountWheel:GetComponentInChildren(typeof(U.Canvas)) end
                local cam = (alive(cv) and alive(cv.rootCanvas)) and cv.rootCanvas.worldCamera or nil
                for idx = 1, 8 do
                    local nm = (idx == 1) and "cellMountRoulette" or ("cellMountRoulette (" .. tostring(idx - 1) .. ")")
                    local cell = pr:Find(nm)
                    if alive(cell) then
                        local btn = cell:Find("content/btn")
                        local target = alive(btn) and btn or cell
                        local sp = U.RectTransformUtility.WorldToScreenPoint(cam, target.position)
                        slotParts[#slotParts+1] = string.format("[%.1f,%.1f]", sp.x, sh - sp.y)
                    else
                        slotParts[#slotParts+1] = "[-1,-1]"
                    end
                end
            end
        end
    end)
    return string.format('{"slot":%d,"satiety":%.1f,"wheelOpen":%s,"slots":[%s]}',
        eqSlot, satiety, wheelOpen and "true" or "false", table.concat(slotParts, ","))
end

rawset(_G, "__NAV_TELEM_STEP", function()
    local px, py, pz = 0, 0, 0
    local hasHero = false
    local mounted, flying, gliding = false, false, false
    local inBattle, checkBattle, canMount = false, false, true

    pcall(function()
        if L_PlayerManager then
            local p = L_PlayerManager:getMainControlEntityPos()
            if p then
                px, py, pz = p.x, p.y, p.z
                hasHero = true
            end
            mounted = L_PlayerManager:isInMounting() and true or false
            flying  = L_PlayerManager:inMountFly() and true or false
            gliding = L_PlayerManager:inMountGlide() and true or false
        end
        if L_BattleDataManager then
            if L_BattleDataManager.getIsInBattle then
                inBattle = L_BattleDataManager:getIsInBattle() and true or false
            end
            if L_BattleDataManager.checkPlayerBattle then
                checkBattle = L_BattleDataManager:checkPlayerBattle() and true or false
            end
            if L_BattleDataManager.getIsCanMount then
                canMount = L_BattleDataManager:getIsCanMount() and true or false
            end
        end
    end)

    local yaw, pitch = 0, 0
    local fx, fz = 0, 1
    local cam = U.Camera.main
    if alive(cam) then
        local f = cam.transform.forward
        fx, fz = f.x, f.z
        local hlen = math.sqrt(fx*fx + fz*fz)
        if hlen > 0.001 then fx, fz = fx/hlen, fz/hlen end
        yaw = math.deg(math.atan(fx, fz))
        pitch = math.deg(math.asin(math.max(-1, math.min(1, f.y))))
        if not hasHero then
            local cp = cam.transform.position
            px, py, pz = cp.x, cp.y, cp.z
        end
    end

    local wid = 0
    pcall(function() wid = World.proxyCenter.curWorldId or 0 end)

    targetPoll = targetPoll + 1
    if targetPoll >= 2 then
        targetPoll = 0
        pcall(function()
            local tp = _NAV_STATE_DIR .. "\\target.txt"
            if File.Exists(tp) then
                local s = File.ReadAllText(tp)
                if s ~= lastTargetStr then
                    lastTargetStr = s
                    local parts = {}
                    for tok in s:gmatch("[^,]+") do parts[#parts+1] = tok end
                    gx, gy, gz = tonumber(parts[1]), tonumber(parts[2]), tonumber(parts[3])
                    tpX, tpZ = tonumber(parts[4]), tonumber(parts[5])
                    tpName = parts[6] and cleanText(parts[6]) or ""
                    tpWid = tonumber(parts[7])
                end
            end
        end)
    end

    local bmOpen, sw, sh, tsx, tsy, bsx, bsy, popx, popy, bmTitle, wbx, wby, wmOpen, domainsJson = findBigMapInfo(wid)
    maybeExportLiveChests(wid)
    local interactJson = bmOpen and '{"count":0,"selected":"","items":[]}' or readInteractiveInfo()
    local mountJson = readMountInfo(sw, sh)

    local rF, rFL, rFR, rUP, rDN, rFDN = 35, 35, 35, 35, 35, 35
    local losClear = false
    local playerSkyClear = true
    local goalSkyClear = true
    if not bmOpen then
        pcall(navStepJob)
        local oy = py + 1.5
        local flx, flz = fx*0.7071 - fz*0.7071, fz*0.7071 + fx*0.7071
        local frx, frz = fx*0.7071 + fz*0.7071, fz*0.7071 - fx*0.7071
        rF  = ray_bucket(px, oy, pz, fx, 0, fz)
        rFL = ray_bucket(px, oy, pz, flx, 0, flz)
        rFR = ray_bucket(px, oy, pz, frx, 0, frz)
        rUP = ray_bucket(px, oy, pz, 0, 1, 0)
        rDN = ray_bucket(px, oy, pz, 0, -1, 0)
        -- v1.3.0: Forward ground drop probe (2.5m ahead downward) for bridge/cliff edge safety
        rFDN = ray_bucket(px + fx * 2.5, oy, pz + fz * 2.5, 0, -1, 0)
        playerSkyClear = not blocked(px, oy + 0.3, pz, px, oy + 55.0, pz)
        if gx and gy and gz then
            local dx, dy, dz = gx - px, (gy + 1.5) - oy, gz - pz
            local d = math.sqrt(dx*dx + dy*dy + dz*dz)
            if d <= 2.5 then losClear = true
            else
                local s = (d - 2.0) / d
                losClear = not blocked(px, oy, pz, px + dx*s, oy + dy*s, pz + dz*s)
            end
            if d <= 140.0 then
                goalSkyClear = not blocked(gx, gy + 1.8, gz, gx, gy + 55.0, gz)
            end
        end
    end

    local inGameplay = true
    local uiDebug = ""
    local cursorVis = false
    local uiPopup = false
    local uiPages = ""
    pcall(function()
        cursorVis = (U.Cursor.visible == true)
    end)
    pcall(function()
        local mr = rawget(_G, "__AZURLUA_WORLD_RADAR_BETA")
        if mr then
            if mr.cachedInGameplay ~= nil then inGameplay = mr.cachedInGameplay and true or false end
            if mr.uiDebug then uiDebug = tostring(mr.uiDebug) end
        end
    end)
    pcall(function()
        local mgr = CS.Azur.Gameplay.UIManager
        local vals = CS.System.Enum.GetValues(typeof(CS.Azur.Gameplay.EUIGroup))
        local plist = {}
        for i = 0, vals.Length - 1 do
            local g = vals:GetValue(i)
            local okP, top = pcall(mgr.GetShowedTopPage, g)
            if okP and top ~= nil then
                local tn = (type(top) == "string") and top or (top.pageName or tostring(top))
                if tn and tn ~= "" and tn ~= "pageMainCity" and tn ~= "pageFps" and tn ~= "pageMiniMap" and tn ~= "pageHud" then
                    plist[#plist + 1] = tostring(g) .. ":" .. tostring(tn)
                    if not bmOpen then
                        uiPopup = true
                    end
                end
            end
        end
        uiPages = table.concat(plist, ";")
    end)

    return string.format(
        '{"worldId":%d,"hasHero":%s,"mounted":%s,"flying":%s,"gliding":%s,"inBattle":%s,"checkBattle":%s,"canMount":%s,"inGameplay":%s,"cursorVis":%s,"uiPopup":%s,"uiPages":"%s","uiDebug":"%s","x":%.2f,"y":%.2f,"z":%.2f,"yaw":%.1f,"pitch":%.1f,"losClear":%s,"playerSkyClear":%s,"goalSkyClear":%s,"rays":{"F":%.1f,"FL":%.1f,"FR":%.1f,"UP":%.1f,"DN":%.1f,"FDN":%.1f},"bigmap":{"open":%s,"sw":%d,"sh":%d,"tp_x":%.1f,"tp_y":%.1f,"btn_x":%.1f,"btn_y":%.1f,"pop_x":%.1f,"pop_y":%.1f,"title":"%s","wb_x":%.1f,"wb_y":%.1f,"wm_open":%s,"domains":%s},"interact":%s,"mount":%s}',
        wid, hasHero and "true" or "false",
        mounted and "true" or "false", flying and "true" or "false", gliding and "true" or "false",
        inBattle and "true" or "false", checkBattle and "true" or "false", canMount and "true" or "false",
        inGameplay and "true" or "false", cursorVis and "true" or "false", uiPopup and "true" or "false",
        jsonEsc(uiPages), jsonEsc(uiDebug),
        px, py, pz, yaw, pitch, losClear and "true" or "false",
        playerSkyClear and "true" or "false", goalSkyClear and "true" or "false",
        rF, rFL, rFR, rUP, rDN, rFDN,
        bmOpen and "true" or "false", sw, sh, tsx, tsy, bsx, bsy, popx, popy,
        jsonEsc(bmTitle), wbx, wby, wmOpen and "true" or "false", domainsJson,
        interactJson,
        mountJson
    )
end)

return "OK"

]====]
