-- the orders of td_driver_swap.scn: the pair goes, stands, and turns round, for which its two drivers change places. then it stands,
-- the driver now in the engine b leaves the other engine, and the one left there gets an order to go
local api = eu07.events
local orders = {
	{1, "front", "Shunt", -1, 0},
	{60, "front", "ShuntVelocity", 0, 0},
	{100, "front", "Change_direction", 0, 0},
	{140, "rear", "ShuntVelocity", 0, 0},
	{180, "rear", "Shunt", 0, 0},
	{260, "front", "Shunt", -1, 0},
}
local engines = {}
local started = false

for i, order in ipairs(orders) do
	api.event_create("autotest_order" .. i, order[1], 0, function()
		api.dynobj_putvalues(engines[order[2]], {str = order[3], num1 = order[4], num2 = order[5]})
	end)
end

api.event_create("autotest_look", 320, 0, function()
	local going = math.abs(api.dynobj_getvelocity(engines.front)) > 10
	api.writelog("autotest: the engine left by the swap " .. (going and "goes" or "stands"))
end)

-- eventall0 of the track of the engines, for each of them, over and over while they stand there
api.event_create("autotest_go", 0, 0, function(_, activator)
	if not activator or started then return end
	engines[api.dynobj_getname(activator):match("_b$") and "rear" or "front"] = activator
	if not (engines.front and engines.rear) then return end
	started = true
	for i = 1, #orders do
		api.event_dispatch_n("autotest_order" .. i)
	end
	api.event_dispatch_n("autotest_look")
end)
