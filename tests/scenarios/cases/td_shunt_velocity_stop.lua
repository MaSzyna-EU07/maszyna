-- the orders of td_shunt_velocity_stop.scn: to go, to stand 60 s later, on the way, and to go on another 80 s later
local api = eu07.events
local orders = {
	{0, "Shunt", -1, 0},
	{60, "ShuntVelocity", 0, 0},
	{140, "ShuntVelocity", 20, 0},
}
local vehicle

for i, order in ipairs(orders) do
	api.event_create("autotest_order" .. i, order[1], 0, function()
		api.dynobj_putvalues(vehicle, {str = order[2], num1 = order[3], num2 = order[4]})
	end)
end

-- event0 of the track of the shunter, over and over while it stands there
api.event_create("autotest_go", 0, 0, function(_, activator)
	if vehicle or not activator then return end
	vehicle = activator
	for i = 1, #orders do
		api.event_dispatch_n("autotest_order" .. i)
	end
end)
