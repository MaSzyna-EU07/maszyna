-- the orders of td_driver_swap_en57.scn: the train goes, stands and turns round, for which its two drivers change places
local api = eu07.events
local first
local orders = {
	{1, "Shunt", -1, 0},
	{100, "ShuntVelocity", 0, 0},
	{140, "Change_direction", 0, 0},
}

for i, order in ipairs(orders) do
	api.event_create("autotest_order" .. i, order[1], 0, function()
		api.dynobj_putvalues(first, {str = order[2], num1 = order[3], num2 = order[4]})
	end)
end

api.event_create("autotest_look", 200, 0, function()
	local going = math.abs(api.dynobj_getvelocity(first)) > 10
	api.writelog("autotest: the train turned round " .. (going and "goes" or "stands"))
end)

-- eventall0 of the track of the train, for each of its vehicles, over and over while they stand there; the first one gets the orders
api.event_create("autotest_go", 0, 0, function(_, activator)
	if first or not activator or not api.dynobj_getname(activator):match("_swap$") then return end
	first = activator
	for i = 1, #orders do
		api.event_dispatch_n("autotest_order" .. i)
	end
	api.event_dispatch_n("autotest_look")
end)
