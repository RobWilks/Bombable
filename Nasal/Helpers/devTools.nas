# Set your property
setprop("/sim/ai/scenario", "BOMB-MarinCountyNineA6M5ThreeB17");

# Tell FlightGear to save this property to autosave.xml on exit
var node = props.globals.getNode("/sim/ai/scenario", 1);
node.setAttribute("archive", 1);

debug.dump(teams);

debug.dump(bombable.targetData);

var myNodeName1 = "/ai/models/ship[1]";
var ats = bombable.attributes[myNodeName1];
print(ats.loopids.ground_loopid);
ats.loopids.ground_loopid=14;
print(ats.loopids.updateWptHeading_loopid);
ats.loopids.updateWptHeading_loopid=14;

var myNodeName1 = "/ai/models/ship[1]";
var ats = bombable.attributes[myNodeName1];
var key = "controls";
foreach (var elem; keys(ats)) print (elem,": ",ats[elem]);
foreach (var elem; keys(ats[key])) print (elem,": ",ats[key][elem]);

var myNodeName1 = "/ai/models/static";
var ctrls = bombable.attributes[myNodeName1].controls;
var key = "animation";
foreach (var elem; keys(ctrls[key])) print (elem,": ",ctrls[key][elem]);

debug.dump(ats.weapons);
debug.dump(ats.evasions);
debug.dump(ats.attacks);
debug.dump(ats.controls);

debug.dump(ats.index);
debug.dump(ats.shooterIndex);
debug.dump(ats.targetIndex);

debug.dump(bombable.bombableMenu);

bombable.dodge("/ai/models/aircraft", 1, 1);
bombable.dodge("/ai/models/aircraft[1]", 1, 1);
bombable.dodge("/ai/models/aircraft[2]", 1, 1);



print(fast_trig.sin(math.pi/6));
print(math.sin(math.pi / 6));

var myNodeName1 = "/ai/models/aircraft";
var ats = bombable.attributes[myNodeName1];
debug.dump(ats.loopids);

var myNodeName1 = "/ai/models/aircraft[4]";
var ats = bombable.attributes[myNodeName1];
debug.dump(ats.loopids);

print(bombable.un_variable_safe(""));

var dumpLoopId = func(nodeName) {
		var ats = bombable.attributes[nodeName];
        print(nodeName);
		# Iterate over all dynamic loop keys present in ats
        var s = "";
		foreach (var raw_key; keys(ats.loopids))
		{
           s = s ~ raw_key ~ ", "; 
        }
        print(s);
}
var myNodeName1 = "/ai/models/aircraft";
dumpLoopId(myNodeName1);
dumpLoopId("/ai/models/aircraft[4]");
dumpLoopId("");

debug.dump(bombable.nodeNames);

print(bombable.bombable_epoch);
bombable.resetTerrainFires();
print(bombable.bombable_epoch);



setprop("/sim/presets/elevation-ft", 1000);
var myNodeName = "/ai/models/aircraft";
            var distHdg = bombable.courseToAirport(myNodeName); # returns a hash or nil
        if (distHdg != nil) {
            var dist = distHdg.distance;
            var courseToTarget_deg = distHdg.heading; # absolute bearing
            
            # Fix: closing parenthesis on getprop
            var oldHdg = getprop("" ~ myNodeName ~ "/controls/flight/target-hdg") ?? 0;
            
            setprop("" ~ myNodeName ~ "/controls/flight/target-hdg", courseToTarget_deg);
            print(sprintf("Bombable: updated target heading for %s from %.1f to %.1f", myNodeName, oldHdg, courseToTarget_deg));
        }

	var ats = bombable.attributes[myNodeName];
	# skill ranges 0-6
	var skill = bombable.calcPilotSkill (myNodeName);
	print (rand() < skill / 6 * (1.0 - ats.damage));





##################### find_closest_runway_details ##########################
# Queries airportinfo(icao) and finds the runway best aligned with mainAC_heading.
# Returns a hash containing ID, heading (deg), length (m/ft), and threshold coordinates (lat/lon).
# Returns nil if the airport ICAO code is not found in apt.dat.

var find_closest_runway_details = func(icao, mainAC_heading) {
    # 1. Fetch and validate airport existence
    var apt = airportinfo(icao);
    if (apt == nil) {
        print("Error: Airport '" ~ icao ~ "' not found in apt.dat database.");
        return nil;
    }

    # Normalize target heading to [0, 360) range using geo.nas
    var target_hdg = geo.normdeg(mainAC_heading);
    
    var best_rwy = nil;
    var min_diff = 999.0;

    # 2. Iterate through available runways and find the closest heading match
    var rwy_keys = keys(apt.runways);
    foreach (var rwy_id; rwy_keys) {
        var rwy = apt.runways[rwy_id];
        
        # Shortest arc difference across 0/360 boundary
        var diff = abs(geo.normdeg180(rwy.heading - target_hdg));

        if (diff < min_diff) {
            min_diff = diff;
            best_rwy = rwy;
        }
    }

    # 3. Construct and return result hash
    if (best_rwy != nil) {
        var result = {
            id: best_rwy.id,
            heading: best_rwy.heading,
            length_m: best_rwy.length,
            length_ft: best_rwy.length * 3.28084,
            lat: best_rwy.lat,
            lon: best_rwy.lon
        };

        var elev = geo.elevation(result.lat, result.lon);
        var elev_ft = elev * M2FT;

        # Print summary to console
        print(sprintf("\n--- Selected Runway Details for %s ---", icao));
        print(sprintf("Runway ID  : %s", result.id));
        print(sprintf("Heading    : %.2f deg (Off by %.2f deg)", result.heading, min_diff));
        print(sprintf("Length     : %.0f ft (%.1f m)", result.length_ft, result.length_m));
        print(sprintf("Threshold  : Lat %.6f, Lon %.6f", result.lat, result.lon));
        print(sprintf("Elevation  : %.2f m %.2f ft", elev, elev_ft));

        return result;
    }

    return nil;
}
# Fetch airport object by ICAO
var airport_name = "ROAH";
result = find_closest_runway_details(airport_name, 180.0);
var GeoCoord = geo.Coord.new();

print(math.sqrt(2));


GeoCoord.set_latlon(result.lat, result.lon);
var alt_m = bombable.elev_m(GeoCoord.lat(), GeoCoord.lon());
print("alt_m = ", alt_m);

##################### get elev near object ##########################
var GeoCoord = geo.Coord.new();
var myNodeName = "/ai/models/static";
var dLat = 1e-5;
var dLon = 1e-5;
var lat = getprop(""~myNodeName~"/position/latitude-deg");
var lon = getprop(""~myNodeName~"/position/longitude-deg");
GeoCoord.set_latlon(lat + dLat, lon + dLon);
var alt_m = bombable.elev_m(GeoCoord.lat(), GeoCoord.lon());
print("alt_m = ", alt_m);


##################### check teams ##########################


			var teamName = "W";
            var count = bombable.teams[teamName].count;
			if (count < size(bombable.teams[teamName].indices)) {
                print("error: " ~ count);
            } # check to ensure scenario definition and extension files are consistent

##################### process_offsets ##########################
var process_offsets = func(icao, offsets, is_runway_aligned = 0) {
    # Find the airport object
    var apt = airportinfo(icao);
    if (apt == nil) {
        print("Airport " ~ icao ~ " not found.");
        return [];
    }
    
    # Get the main runway
    var rwys = apt.runways;
    var rwy_keys = keys(rwys);
    if (size(rwy_keys) == 0) {
        print("No runways found for airport " ~ icao);
        return [];
    }
    
    var main_rwy = rwys[rwy_keys[0]];
    
    # Extract runway properties
    var base_lat  = main_rwy.lat;
    var base_lon  = main_rwy.lon;
    var rwy_heading = main_rwy.heading;

    var result_points = [];

    foreach (var pair; offsets) {
        # Construct the geo.Coord object
        var target_pos = geo.Coord.new();
        target_pos.set_latlon(base_lat, base_lon);

        if (is_runway_aligned) {
            var d_parallel = pair[0]; # Parallel along runway heading (m)
            var d_perp     = pair[1]; # Perpendicular right of runway heading (m)

            if (d_parallel != 0) {
                var hdg_p = (d_parallel >= 0) ? rwy_heading : math.fmod(rwy_heading + 180.0, 360.0);
                target_pos.apply_course_distance(hdg_p, math.abs(d_parallel));
            }

            if (d_perp != 0) {
                var hdg_perp = (d_perp >= 0) ? math.fmod(rwy_heading + 90.0, 360.0) : math.fmod(rwy_heading + 270.0, 360.0);
                target_pos.apply_course_distance(hdg_perp, math.abs(d_perp));
            }

        } else {
            var dx = pair[0]; # Easting (m)
            var dy = pair[1]; # Northing (m)

            if (dx != 0) {
                var hdg_x = (dx >= 0) ? 90.0 : 270.0;
                target_pos.apply_course_distance(hdg_x, math.abs(dx));
            }

            if (dy != 0) {
                var hdg_y = (dy >= 0) ? 0.0 : 180.0;
                target_pos.apply_course_distance(hdg_y, math.abs(dy));
            }
        }

        var new_lat = target_pos.lat();
        var new_lon = target_pos.lon();

        # Calculate elevation dynamically for the target coordinate:
        # Option 1: Use geo.elevation(lat, lon)
        var elev = geo.elevation(new_lat, new_lon);

        # Fallback to main runway elevation if scenery terrain at point is unloaded (nil)
        if (elev == nil) {
            var info = geodinfo(new_lat, new_lon);
            if (info != nil and info[0] != nil) {
                elev = info[0];
            } else {
                elev = main_rwy.elevation;
            }
        }

        var elev_ft = elev * M2FT;
        append(result_points, [new_lat, new_lon, elev]);

        # Output formatted for FlightGear scenario XML files
        print('<latitude type="double">' ~ sprintf("%.8f", new_lat) ~ '</latitude>');
        print('<longitude type="double">' ~ sprintf("%.8f", new_lon) ~ '</longitude>');
        print('<altitude>' ~ sprintf("%.2f", elev_ft) ~ '</altitude>');
    }

    return result_points;
};

var airportName = "EGOD";
var offsets =[
    [0, 0],
    [4, 0],
    [8, 0],
    [12, 0],
    [16, 0],
    [20, 0],
    [-0, 0],
    [-4, 0],
    [-8, 0],
    [-12, 0],
    [-16, 0],
    [-20, 0],
];
# var offsets =[
#     [25, 12],
#     [-25,-12],
#     [50,25],
#     [-50,-25]
# ];
var result = process_offsets(airportName, offsets, 1);
debug.dump(result);

##################### dump attributes of ai model ##########################

var myNodeName = "/ai/models/static";
var ats = bombable.attributes[myNodeName];
debug.dump(ats);

debug.dump(bombable.nodeNames);

##################### fireAIWeapon (working) ##########################
# AA gun
var myNodeName = "/ai/models/static";
var ats = bombable.attributes[myNodeName];
var weaps=ats.weapons;
var time_sec = 2.0;
var speed=700;
var elem="flak_gun_88mm_left";
bombable.fireAIWeapon (time_sec, myNodeName, elem, speed);
var elem="flak_gun_88mm_centre";
bombable.fireAIWeapon (time_sec, myNodeName, elem, speed);
var elem="flak_gun_88mm_right";
bombable.fireAIWeapon (time_sec, myNodeName, elem, speed);

#b17
var myNodeName = "/ai/models/aircraft";
var ats = bombable.attributes[myNodeName];
var weaps=ats.weapons;
var time_sec = 2.0;
var speed=700;
var elem="rear_gun";
bombable.fireAIWeapon (time_sec, myNodeName, elem, speed);
var elem="chin_turret_gun";
bombable.fireAIWeapon (time_sec, myNodeName, elem, speed);
var elem="belly_gun";
bombable.fireAIWeapon (time_sec, myNodeName, elem, speed);
var elem="top_turret_gun";
bombable.fireAIWeapon (time_sec, myNodeName, elem, speed);

#f6f
var myNodeName = "/ai/models/aircraft[1]";
var ats = bombable.attributes[myNodeName];
var weaps=ats.weapons;
var time_sec = 2.0;
var speed=700;
var elem="front_gun_left";
bombable.fireAIWeapon (time_sec, myNodeName, elem, speed);
var elem="front_gun_right";
bombable.fireAIWeapon (time_sec, myNodeName, elem, speed);

#a62m
var myNodeName = "/ai/models/aircraft[2]";
var ats = bombable.attributes[myNodeName];
var weaps=ats.weapons;
var time_sec = 3.0;
var speed=700;
var elem="front_gun";
bombable.fireAIWeapon (time_sec, myNodeName, elem, speed);
var elem="front_cannon";
bombable.fireAIWeapon (time_sec, myNodeName, elem, speed);

#WW2jeep
var myNodeName = "/ai/models/ship";
var ats = bombable.attributes[myNodeName];
var weaps=ats.weapons;
var time_sec = 3.0;
var speed=700;
var elem="jeep_MG";
bombable.fireAIWeapon (time_sec, myNodeName, elem, speed);

#Leopard
var myNodeName = "/ai/models/ship";
var ats = bombable.attributes[myNodeName];
var weaps=ats.weapons;
var time_sec = 3.0;
var speed=700;
var elem="main_gun";
bombable.fireAIWeapon (time_sec, myNodeName, elem, speed);
var elem="turret_MG";
bombable.fireAIWeapon (time_sec, myNodeName, elem, speed);
##################### add model ##########################
# var weapon_node = ai_node.getNode("models/model[13]", 1);

# Populate values
# weapon_node.setDoubleValue("offset-x", 0.0);
# weapon_node.setDoubleValue("offset-y", 0.0);
# weapon_node.setDoubleValue("offset-z", 0.0);
# weapon_node.setDoubleValue("speed", 750.0);
# weapon_node.setDoubleValue("projectile-startsize", 0.3); # Larger size for high visibility testing
# weapon_node.setDoubleValue("projectile-endsize", 0.1);
# weapon_node.setBoolValue("ai-weapon-firing", 1);
# setprop("/bombable/menusettings/fire-particles/ai-weapon-fire-visual-trigger", 1);

var ai_node = props.globals.getNode("ai/models").getChildren("static")[0];

fgcommand("add-model", props.Node.new({
    "path": "AI/Aircraft/Fire-Particles/myTracer.xml",
    "latitude-deg-prop":  ai_node.getPath() ~ "/position/latitude-deg",
    "longitude-deg-prop": ai_node.getPath() ~ "/position/longitude-deg",
    "elevation-ft-prop":   ai_node.getPath() ~ "/position/altitude-ft",
    "heading-deg-prop":    ai_node.getPath() ~ "/orientation/true-heading-deg",
    "pitch-deg-prop":      ai_node.getPath() ~ "/orientation/pitch-deg",
    "roll-deg-prop":       ai_node.getPath() ~ "/orientation/roll-deg"
}));
##################### dump branch of property tree ##########################

var myNodeName = "/ai/models/static";
var ats = bombable.attributes[myNodeName];
var key = "controls";
if (contains(ats, key)) {
debug.dump(ats[key]);
}
else
{
    print(key ~ " is not a key");
}
foreach (var key; keys(ats)) print (key);
print("exploded = ",ats.exploded);
print("damage = ",ats.damage);
print("onGround = ",ats.controls.onGround);



var myNodeName = "/ai/models/aircraft[1]";
var ats = bombable.attributes[myNodeName];
var key = "altitudes";
if (contains(ats, key)) {
# debug.dump(ats[key]);
}
else
{
    print(key ~ " is not a key");
}
foreach (var elem; keys(ats[key])) print (elem,": ",ats[key][elem]);



var myNodeName = "/ai/models/aircraft[1]";
var ats = bombable.attributes[myNodeName];
var key = "controls";
foreach (var elem; keys(ats[key])) print (elem,": ",ats[key][elem]);
var key = "altitudes";
foreach (var elem; keys(ats[key])) print (elem,": ",ats[key][elem]);

print("loopid", ats.loopids.updateWptHeading_loopid);
print("loopid", ats.loopids.ground_loopid);

print("exploded = ",ats.exploded);
print("damage = ",ats.damage);
print("onGround = ",ats.controls.onGround);

var weaps=ats.weapons;
debug.dump(weaps.top_turret_gun);
##################### print all loopids ##########################

# Iterate through all configured nodes in bombable.nodeNames
foreach (var myNodeName; bombable.nodeNames) {
    if (myNodeName == nil) continue;
    
    var ats = bombable.attributes[myNodeName];
    print("--------------------------------------------------");
    print("Node: ", myNodeName);
    
    if (ats == nil) {
        print("  -> ats is nil");
        continue;
    }
    
    if (contains(ats, "loopids") and ats.loopids != nil) {
        print("  loopids keys & values:");
        foreach (var elem; keys(ats.loopids)) {
            print("    ", elem, " : ", ats.loopids[elem]);
        }
    } else {
        print("  -> 'loopids' key missing or nil in ats");
    }
}
print("--------------------------------------------------");

var myHash = {roll: {target_roll: }};
print (myHash.roll.target_roll == nil);
print(myHash["pitch"] == nil);
myHash.roll.target_roll = 5;
print (myHash.roll.target_roll == nil);
myHash.roll.target_roll = nil;
print (myHash.roll.target_roll == nil);
debug.dump(myHash);

##################### test rate of turn vs rudder angle ##########################
var myNodeName = "/ai/models/static";
var ats=bombable.attributes[myNodeName];
print(ats.type);
var dodgeAmount_deg = 40.0;
var dodgeDelay = 7.0;
bombable.dodge(myNodeName, dodgeAmount_deg, dodgeDelay);


var myNodeName = "/ai/models/aircraft[1]";
var ats=bombable.attributes[myNodeName];
print ("damage = ",ats.damage);
# ats.damage = 0.81;
bombable.add_damage(.35,"nonweapons", myNodeName);

var newSpd =  16.5;
var hdg = getprop(""~myNodeName~"/orientation/true-heading-deg");
setprop(""~myNodeName~"/controls/tgt-speed-kts", newSpd);
setprop(""~myNodeName~"/velocities/speed-kts", newSpd);
setprop(""~myNodeName~"/surface-positions/rudder-pos-deg", dodgeAmount_deg);
settimer(func{
    setprop(""~myNodeName~"/surface-positions/rudder-pos-deg", 0);
    var deltaHdg = getprop(""~myNodeName~"/orientation/true-heading-deg") - hdg;
    var turnRate = deltaHdg / dodgeDelay;
    print(sprintf("change in heading= %d rudder= %.2f speed= %d turn rate= %.2f", 
        getprop(""~myNodeName~"/orientation/true-heading-deg") - hdg, 
        dodgeAmount_deg, 
        newSpd,
        turnRate)); 
    }, dodgeDelay);



##################### test updateWptHeading ##########################

# skill ranges 0-6
var skill = bombable.calcPilotSkill (myNodeName);
var threshold1 = 5000;
var threshold2 = 500;
var myHeading_deg = ats.heading; # if further away than threshold 1 stasy on heading in initial scenario
if (rand() < skill / 6 * (1.0 - ats.damage)) {
    if (!ats.jobDone) {
    var distHdg = bombable.courseToAirport (myNodeName); # returns a hash
    var dist = distHdg.distance;
        if (dist[0] < threshold2) {
            ats.jobDone = 1;
            var msg = bombable.getCallSign(myNodeName) ~ " reached target.  Mission accomplished.  Returning to base.";
            bombable.dodge(myNodeName);
            gui.popupTip(msg, 5);				
            mainStatusPopupTip (msg, 5);
            debprint ("Bombable: "~msg);
            myHeading_deg = math.fmod(myHeading_deg + 180, 360);
            ats.heading = myHeading_deg; # update the default heading so as to return to base
        }
        elsif (dist[0] < threshold1) {
            myHeading_deg = distHdg.heading; # set course heading for target
        }
    } 
    var oldHdg = getprop("" ~ myNodeName ~ "/controls/flight/target-hdg");
    if (abs(oldHdg - myHeading_deg) > 2) {
        setprop("" ~ myNodeName ~ "/controls/flight/target-hdg", myHeading_deg);
        debprint(sprintf("Bombable: updated target heading for %s from %.1f to %.1f", myNodeName, oldHdg, myHeading_deg));
    }
}


###################### get scenario info ####################

	var scenarioName = getprop("/sim/ai/scenario");
	if (scenarioName == nil) 
	{
		scenarioName = "BOMB-Llandbehr_Type45_F15_rocket";
		bombable.debprint("error: no scenario found, using default scenario "~scenarioName);
	} 
	else
	{
		bombable.debprint("starting scenario "~scenarioName);
	}
	# Construct file path relative to addon path
	var scenarioFilePath = getprop("/sim/fg-aircraft") ~ "/../../Scenarios/" ~ scenarioName ~ ".xml";
	
	# Load XML into a temporary property branch
	var targetTree = props.globals.getNode("/sim/ai/bombable-temp", 1);
	if (!io.read_properties(scenarioFilePath, targetTree)) {
		bombable.debprint("startScenario: Error loading file " ~ scenarioFilePath);
		return;
	}

	# Parse static model entries from the sister <scenario> block
    var staticEntries = [];
	var scenarioNode = targetTree.getNode("scenario");
    
    if (scenarioNode != nil) {
        foreach (var eNode; scenarioNode.getChildren("entry")) {
            var typeNode = eNode.getNode("type");
            if (typeNode != nil and typeNode.getValue() == "static") {
                var nameVal = eNode.getNode("name", 1).getValue();
                var latVal  = eNode.getNode("latitude", 1).getValue();
                var lonVal  = eNode.getNode("longitude", 1).getValue();

                if (nameVal != nil and latVal != nil and lonVal != nil) {
                    append(staticEntries, {
                        name : nameVal,
                        lat  : latVal,
                        lon  : lonVal
                    });
                }
            }
        }
    }
    
	# # Execute immediate lat-lon matching and name injection
    # if (size(staticEntries) > 0) {
    #     assignStaticNames(staticEntries);
    # }

	# Locate the extension root node
    var extensionRoot = targetTree.getNode("extension");
    if (extensionRoot == nil) {
        bombable.debprint("startScenario: Error - No <extension> block found in scenario " ~ scenarioName);
        return;
    }

	# Dynamically construct the scenario hash from loaded properties
	var scenario = [];
	var groupNodes = extensionRoot.getChildren("group");
	
	foreach (var gNode; groupNodes) {
		var offsetList = [];
		
		var offsetsNode = gNode.getNode("offsets");
		if (offsetsNode != nil) {
			foreach (var oNode; offsetsNode.getChildren("offset")) {
				append(offsetList, [
					oNode.getNode("behind", 1).getValue() or 0,
					oNode.getNode("right", 1).getValue() or 0,
					oNode.getNode("up", 1).getValue() or 0
				]);
			}
		}

		# Build base group hash
        var groupData = {
            team        : gNode.getNode("team", 1).getValue(),
            target      : gNode.getNode("target", 1).getValue(),
            arrivalTime : gNode.getNode("arrivalTime", 1).getValue(),
            airSpeed    : gNode.getNode("airSpeed", 1).getValue() * KT2MPS,
            airportName : gNode.getNode("airportName", 1).getValue(),
            heading     : gNode.getNode("heading", 1).getValue(),
            alt         : gNode.getNode("alt", 1).getValue(), #ft
            offsets     : offsetList
        };

        # Only assign the key if <flightpath> tag exists
        var fpNode = gNode.getNode("flightpath");
        if (fpNode != nil) {
            groupData["flightpath"] = {
                name          : fpNode.getNode("name", 1).getValue(),
                segmentLength : fpNode.getNode("segmentLength", 1).getValue()
            };
        }

        append(scenario, groupData);
	}

	# Clear the temporary property tree
	targetTree.remove();

    debug.dump(scenario);

###################### test geocord navigation ####################    

    var GeoCoord = geo.Coord.new();
    var GeoCoord2 = geo.Coord.new();    

    var from = airportinfo("ROAH"); # provides lat, lon, alt of airport
    var o = [-1500,0,0];


    GeoCoord.set_latlon(from.lat, from.lon);
    var dist = 0;
    var heading = 177.59;
    GeoCoord.apply_course_distance(heading + 180, dist);
    GeoCoord2.set_latlon ( GeoCoord.lat(), GeoCoord.lon());
    var myHeading = math.atan2(o[1], -o[0]) * R2D;
    var deltaHeading = heading + myHeading ;
    dist2me = math.sqrt(o[0]*o[0] + o[1]*o[1]); 
    GeoCoord2.apply_course_distance(deltaHeading, dist2me);    #frontreardist in meters
    var lat = GeoCoord.lat();
    var lon = GeoCoord.lon();
    var lat2 = GeoCoord2.lat();
    var lon2 = GeoCoord2.lon();
    print(GeoCoord.lat() ~ " " ~ GeoCoord.lon());
    print(GeoCoord2.lat() ~ " " ~ GeoCoord2.lon());

###################### add scene marker ####################    
# 1. Define target coordinates and elevation (in meters)

var addMarker = func(lat, lon) {
        var elev_m = geo.elevation(lat, lon); # Get ground level automatically

        if (elev_m == nil) {
            elev_m = 0; # Fallback if terrain is not yet loaded into memory
        }

        # 2. Define path to your 3D model relative to $FG_ROOT or absolute
        # e.g., "Models/Cursor/cursor.ac" or an absolute OS path
        # var model_path = "Models/Autopush/cursor.ac"; 
        var model_path = "Models/Buildings/water-tower.ac"; 

        # 3. Spawn the model on the terrain
        # geo.put_model(path, lat, lon, [elevation_m, heading_deg, pitch_deg, roll_deg]);
        var cursor_node = geo.put_model(model_path, lat, lon, elev_m);

        if (cursor_node != nil) {
            print("Marker successfully placed at: ", lat, ", ", lon);
        } else {
            print("Failed to place marker. Check model path.");
        }
    }

    addMarker(lat, lon);
    addMarker(lat2, lon2);


############### print out FG paths ###############        

print("=== FlightGear Standard Paths ===");
print("FG_ROOT:     ", getprop("/sim/fg-root"));
print("FG_HOME:     ", getprop("/sim/fg-home"));
print("FG_AIRCRAFT: ", getprop("/sim/fg-aircraft"));

# Optional: Print current user scenery and download paths
print("FG_SCENERY:  ", getprop("/sim/fg-scenery"));
print("FG_DOWNLOAD: ", getprop("/sim/terrasync/default-home"));

################ remove all ufo models ##############      

# Fetch the root property node where UFO stores placed models
var models_node = props.globals.getNode("/models");

if (models_node != nil) {
    # Remove all spawned child model nodes from the scene
    models_node.removeChildren("model");
    print("All UFO models removed from scene.");
}

################ print out targetting data for all nodes ##############      
var stripAiModelsPrefix = func(nodeName) {
    if (nodeName == nil or nodeName == "") {
        return "";
    }
    
    var prefix = "/ai/models/";
    var prefixLen = size(prefix);
    
    # Check if nodeName starts with "/ai/models/"
    if (size(nodeName) >= prefixLen and substr(nodeName, 0, prefixLen) == prefix) {
        return substr(nodeName, prefixLen);
    }
    
    return nodeName;
};

foreach (var myNodeName; bombable.nodeNames)
{
    bombable.debprint("==========================");
    bombable.debprint("myNodeName :", stripAiModelsPrefix(myNodeName));
    var ats = bombable.attributes[myNodeName];
    var myTargets = ats.targetIndex;
    var nTargets = size(myTargets);
    if (size(myTargets) < 0) {
        bombable.debprint(stripAiModelsPrefix(myNodeName) ~ " has no targets") ;
    }
    var msg = "";
    foreach (var targetIndex; myTargets) {
        msg = msg ~ stripAiModelsPrefix(bombable.nodeNames[targetIndex]) ~ ", ";
    }
    bombable.debprint("Target list [" ~ msg ~ "]");
    if (!contains(ats, "weapons"))  {
        bombable.debprint ("No weapons");
        continue;
    }
    
    foreach (elem; keys (ats.weapons) ) 
    {	
        var thisWeapon = ats.weapons[elem];
        if (thisWeapon.destroyed == 1) 
        {
            bombable.debprint("" ~ elem ~ " destroyed");
            continue; #skip this weapon if destroyed
        }
        var ind = thisWeapon.aim.target; # index of object to shoot at
        bombable.debprint (elem ~ " is targetting " ~ stripAiModelsPrefix(bombable.nodeNames[ind]));

        if ( bombable.stores.checkWeaponsReadiness ( myNodeName, elem ) == 0) 
        {
            bombable.debprint("" ~ elem ~ " out of ammo");
            continue; # can only shoot if ammo left!
        }
    }
}

################ print out damage on all nodes ##############      
var stripAiModelsPrefix = func(nodeName) {
    if (nodeName == nil or nodeName == "") {
        return "";
    }
    
    var prefix = "/ai/models/";
    var prefixLen = size(prefix);
    
    # Check if nodeName starts with "/ai/models/"
    if (size(nodeName) >= prefixLen and substr(nodeName, 0, prefixLen) == prefix) {
        return substr(nodeName, prefixLen);
    }
    
    return nodeName;
};

foreach (var myNodeName; bombable.nodeNames)
{
    if (myNodeName == "") continue;
    var ats = bombable.attributes[myNodeName];
    bombable.debprint(sprintf("myNodeName :%s damage: %.2f", stripAiModelsPrefix(myNodeName), ats.damage));

}


################ print out targetting data for one node ##############      
var myNodeName = "/ai/models/aircraft";
var ats = bombable.attributes[myNodeName];
var myTargets = ats.targetIndex;
var nTargets = size(myTargets);
debug.dump(bombable.nodeNames);
debug.dump(myTargets);
foreach (elem; keys (ats.weapons) ) 
{	
    var thisWeapon = ats.weapons[elem];
    if (thisWeapon.destroyed == 1) 
    {
        print("" ~ elem ~ " destroyed");
        continue; #skip this weapon if destroyed
    }
    var ind = thisWeapon.aim.target; # index of object to shoot at
    var pos = vecindex(myTargets, ind);
    print (elem ~ " is targetting " ~ ind);
    if ( bombable.stores.checkWeaponsReadiness ( myNodeName, elem ) == 0) 
    {
        print("" ~ elem ~ " out of ammo");
        continue; # can only shoot if ammo left!
    }
}


# ==============================================================================
# replace_placeholders_2 - NOT TESTED
# ==============================================================================

var replace_placeholders_2 = func(str_, target, replacement) {
    if (str_ == nil or target == nil or target == "") return str_;
    
    var res = "";
    var pos = 0;
    var target_len = size(target);
    var str_len = size(str_);
    
    while (pos < str_len) {
        var idx = search(substr(str_, pos), target);
        if (idx == -1) {
            res ~= substr(str_, pos);
            break;
        }
        res ~= substr(str_, pos, idx) ~ replacement;
        pos += idx + target_len;
    }
    
    return res;
};
###############################################################################
# rotate_zxy Test & Benchmark Script
###############################################################################

# 1. Original Implementation
var rotate_zxy_old = func (vector, alpha, beta, gamma) {
    var alpha_rad = alpha * D2R;
    var beta_rad = beta * D2R;
    var gamma_rad = gamma * D2R;
 
    var c_alpha = math.cos(alpha_rad);
    var s_alpha = math.sin(alpha_rad);
    var c_beta = math.cos(beta_rad);
    var s_beta = math.sin(beta_rad);
    var c_gamma = math.cos(gamma_rad);
    var s_gamma = math.sin(gamma_rad);

    var matrix = [
        [
           c_gamma * c_beta + s_gamma * s_alpha * s_beta,
           -s_gamma * c_beta + c_gamma * s_alpha * s_beta,
           c_alpha * s_beta
        ],

        [
            s_gamma * c_alpha,
            c_gamma * c_alpha,
            -s_alpha
        ],

        [
          -c_gamma * s_beta + s_gamma * s_alpha * c_beta,
          s_gamma * s_beta + c_gamma * s_alpha * c_beta,
          c_alpha * c_beta
        ]
    ];

    var x2 = vector[0] * matrix[0][0] + vector[1] * matrix[1][0] + vector[2] * matrix[2][0];
    var y2 = vector[0] * matrix[0][1] + vector[1] * matrix[1][1] + vector[2] * matrix[2][1];
    var z2 = vector[0] * matrix[0][2] + vector[1] * matrix[1][2] + vector[2] * matrix[2][2];

    return [x2, y2, z2];
};

# 2. Optimized Implementation (Method 1: Direct Inlined Math)
var rotate_zxy_new = func (vector, alpha, beta, gamma) {
    var a_rad = alpha * D2R;
    var b_rad = beta * D2R;
    var g_rad = gamma * D2R;
 
    var ca = math.cos(a_rad); var sa = math.sin(a_rad);
    var cb = math.cos(b_rad); var sb = math.sin(b_rad);
    var cg = math.cos(g_rad); var sg = math.sin(g_rad);

    var vx = vector[0]; var vy = vector[1]; var vz = vector[2];

    return [
        vx * (cg * cb + sg * sa * sb) + vy * (sg * ca) + vz * (-cg * sb + sg * sa * cb),
        vx * (-sg * cb + cg * sa * sb) + vy * (cg * ca) + vz * (sg * sb + cg * sa * cb),
        vx * (ca * sb) - vy * sa + vz * (ca * cb)
    ];
};

# 3. Helper to test numerical equality within tolerance
var approx_equal = func(v1, v2, tol = 1e-6) {
    return (math.abs(v1[0] - v2[0]) < tol) and 
           (math.abs(v1[1] - v2[1]) < tol) and 
           (math.abs(v1[2] - v2[2]) < tol);
};

###############################################################################
# Test Suite Execution
###############################################################################

print("\n=======================================================");
print("       RUNNING ROTATE_ZXY ACCURACY & SPEED TEST        ");
print("=======================================================\n");

# Define diverse test cases: [vector, alpha, beta, gamma, description]
var test_cases = [
    [[1.0, 0.0, 0.0],    0.0,   0.0,   0.0, "Identity (Zero rotation)"],
    [[1.0, 0.0, 0.0],    0.0,   0.0,  90.0, "Pure Z rotation (90 deg)"],
    [[0.0, 1.0, 0.0],   45.0,   0.0,   0.0, "Pure X rotation (45 deg)"],
    [[0.0, 0.0, 1.0],    0.0,  30.0,   0.0, "Pure Y rotation (30 deg)"],
    [[1.0, 2.0, 3.0],   15.0,  30.0,  45.0, "Arbitrary positive angles"],
    [[-0.83, 1.11, 2.83], -20.0, 35.0, -110.0, "MG Pivot offset vector with negative angles"],
    [[12.5, -3.4, 0.2],  180.0, -90.0,  270.0, "Extreme/Gimbal angles"]
];

var all_passed = 1;

foreach (var tc; test_cases) {
    var vec   = tc[0];
    var a     = tc[1];
    var b     = tc[2];
    var g     = tc[3];
    var desc  = tc[4];

    var res_old = rotate_zxy_old(vec, a, b, g);
    var res_new = rotate_zxy_new(vec, a, b, g);
    var passed  = approx_equal(res_old, res_new);

    if (!passed) { all_passed = 0; }

    print("Test Case: " ~ desc);
    print("  Input Vector : [" ~ vec[0] ~ ", " ~ vec[1] ~ ", " ~ vec[2] ~ "]");
    print("  Angles (a,b,g): " ~ a ~ ", " ~ b ~ ", " ~ g);
    print("  OLD Output   : [" ~ sprintf("%.6f", res_old[0]) ~ ", " ~ sprintf("%.6f", res_old[1]) ~ ", " ~ sprintf("%.6f", res_old[2]) ~ "]");
    print("  NEW Output   : [" ~ sprintf("%.6f", res_new[0]) ~ ", " ~ sprintf("%.6f", res_new[1]) ~ ", " ~ sprintf("%.6f", res_new[2]) ~ "]");
    print("  Status       : " ~ (passed ? "PASS" : "FAIL *** MISMATCH ***"));
    print("-------------------------------------------------------");
}

print("\nAccuracy Verification Result: " ~ (all_passed ? "ALL TESTS PASSED!" : "SOME TESTS FAILED!"));

###############################################################################
# Performance / Compute Time Benchmark
###############################################################################

print("\n=======================================================");
print("               BENCHMARKING EXECUTION TIME             ");
print("=======================================================");

var iterations = 100000;
print("Running " ~ iterations ~ " iterations per method...\n");

# Benchmark Old Method
var t_start_old = systime();
for (var i = 0; i < iterations; i += 1) {
    var dummy1 = rotate_zxy_old([-0.83, 1.11, 2.83], 15.4, -8.2, 42.1);
}
var t_end_old = systime();
var time_old = t_end_old - t_start_old;

# Benchmark New Method
var t_start_new = systime();
for (var i = 0; i < iterations; i += 1) {
    var dummy2 = rotate_zxy_new([-0.83, 1.11, 2.83], 15.4, -8.2, 42.1);
}
var t_end_new = systime();
var time_new = t_end_new - t_start_new;

# Performance Summary
var speedup = (time_old > 0 and time_new > 0) ? (time_old / time_new) : 0.0;

print("RESULTS:");
print("  OLD Method Total Time: " ~ sprintf("%.4f", time_old) ~ " seconds");
print("  NEW Method Total Time: " ~ sprintf("%.4f", time_new) ~ " seconds");
print("  Performance Improvement: " ~ sprintf("%.2f", speedup) ~ "x faster");
print("=======================================================\n");


#################################### speed tests ############################################

# ==============================================================================
# FlightGear Nasal Speed Test: getprop() vs Node Handle Lookup
# ==============================================================================

var run_property_speed_test = func(iterations = 100000) {
    print(sprintf("\n--- Starting Property Lookup Speed Test (%d iterations) ---", iterations));

    var path = "ai/models/aircraft[0]/position/latitude-deg";
    
    # --------------------------------------------------------------------------
    # Test 1: getprop() Lookup
    # --------------------------------------------------------------------------
    var start_time = systime();
    for (var i = 0; i < iterations; i += 1) {
        var val = getprop(path);
    }
    var elapsed_getprop = systime() - start_time;
    print(sprintf("1. getprop(path) : %.4f seconds", elapsed_getprop));

    # --------------------------------------------------------------------------
    # Test 2: Node Handle Lookup (.getValue())
    # --------------------------------------------------------------------------
    var node = props.globals.getNode(path, 1);
    
    start_time = systime();
    for (var i = 0; i < iterations; i += 1) {
        var val = node.getValue();
    }
    var elapsed_node = systime() - start_time;
    print(sprintf("2. node.getValue(): %.4f seconds", elapsed_node));

    # --------------------------------------------------------------------------
    # Summary
    # --------------------------------------------------------------------------
    if (elapsed_node > 0) {
        var ratio = elapsed_getprop / elapsed_node;
        print(sprintf("--> Cached node access is %.2fx faster than getprop().\n", ratio));
    }
};

run_property_speed_test();

# ==============================================================================
# FlightGear Nasal Speed Test: setprop() vs Node Handle (.setValue())
# Target: position/altitude-ft (Safe for stationary testing)
# ==============================================================================

var run_altitude_set_speed_test = func(iterations = 100000) {
    print(sprintf("\n--- Starting Altitude Write Speed Test (%d iterations) ---", iterations));

    var path = "ai/models/aircraft[0]/position/altitude-ft";
    
    # Read initial altitude once prior to starting the timer
    var base_alt = getprop(path);
    if (base_alt == nil) base_alt = 5000.0; # Fallback if node is uninitialized
    
    # --------------------------------------------------------------------------
    # Test 1: setprop() Lookup and Write
    # --------------------------------------------------------------------------
    var start_time = systime();
    for (var i = 0; i < iterations; i += 1) {
        # Modulating by a fractional value forces C++ listeners to register changes
        setprop(path, base_alt + (i * 0.0001));
    }
    var elapsed_setprop = systime() - start_time;
    print(sprintf("1. setprop(path, val) : %.4f seconds", elapsed_setprop));

    # --------------------------------------------------------------------------
    # Test 2: Node Handle Write (.setValue())
    # --------------------------------------------------------------------------
    var node = props.globals.getNode(path, 1);
    
    start_time = systime();
    for (var i = 0; i < iterations; i += 1) {
        node.setValue(base_alt + (i * 0.0001));
    }
    var elapsed_node = systime() - start_time;
    print(sprintf("2. node.setValue(val): %.4f seconds", elapsed_node));

    # Reset altitude back to baseline after test completes
    node.setValue(base_alt);

    # --------------------------------------------------------------------------
    # Summary
    # --------------------------------------------------------------------------
    if (elapsed_node > 0) {
        var ratio = elapsed_setprop / elapsed_node;
        print(sprintf("--> Cached node write is %.2fx faster than setprop().\n", ratio));
    }
};

run_altitude_set_speed_test();


# ==============================================================================
# FlightGear Nasal Speed Test: Property Node vs. Nasal Hash
# Target: position/altitude-ft (Safe parameter)
# ==============================================================================

var run_storage_speed_test = func(iterations = 1000000) {
    print(sprintf("\n--- Starting Storage Benchmark (%d iterations) ---", iterations));

    var prop_path = "ai/models/aircraft[0]/position/altitude-ft";
    var node = props.globals.getNode(prop_path, 1);
    
    # Establish baseline values
    var base_val = node.getValue();
    if (base_val == nil) base_val = 5000.0;

    var bombable_hash = {
        altitude: base_val,
        health: 100,
        mode: "patrol"
    };

    # --------------------------------------------------------------------------
    # 1. READ TEST: Property Tree vs. Nasal Hash
    # --------------------------------------------------------------------------
    var start_time = systime();
    for (var i = 0; i < iterations; i += 1) {
        var val = node.getValue();
    }
    var elapsed_prop_read = systime() - start_time;

    start_time = systime();
    for (var i = 0; i < iterations; i += 1) {
        var val = bombable_hash.altitude;
    }
    var elapsed_hash_read = systime() - start_time;

    print(sprintf("READ  - Property Node : %.4f seconds", elapsed_prop_read));
    print(sprintf("READ  - Nasal Hash    : %.4f seconds", elapsed_hash_read));
    if (elapsed_hash_read > 0) {
        print(sprintf("--> Nasal Hash READ is %.2fx faster\n", elapsed_prop_read / elapsed_hash_read));
    }

    # --------------------------------------------------------------------------
    # 2. WRITE TEST: Property Tree vs. Nasal Hash
    # --------------------------------------------------------------------------
    start_time = systime();
    for (var i = 0; i < iterations; i += 1) {
        node.setValue(base_val + (i * 0.0001));
    }
    var elapsed_prop_write = systime() - start_time;

    start_time = systime();
    for (var i = 0; i < iterations; i += 1) {
        bombable_hash.altitude = base_val + (i * 0.0001);
    }
    var elapsed_hash_write = systime() - start_time;

    # Reset property node back to baseline
    node.setValue(base_val);

    print(sprintf("WRITE - Property Node : %.4f seconds", elapsed_prop_write));
    print(sprintf("WRITE - Nasal Hash    : %.4f seconds", elapsed_hash_write));
    if (elapsed_hash_write > 0) {
        print(sprintf("--> Nasal Hash WRITE is %.2fx faster\n", elapsed_prop_write / elapsed_hash_write));
    }
};

run_storage_speed_test();

print("\n\n####################\n\n");

io.load_nasal("/home/michael-wilkinson/.fgfs/Nasal/fSim.nas", "fSim");

debug.dump(fSim.state);
fSim.state.tgt_roll = 30;
fSim.state.tgt_pitch = 2;
print(fSim.state.tgt_pitch);
print(fSim.state.tgt_speed);
var ats = fSim.state;
ats.tgt_heading = 179.9;

print (ats.tgt_pitch);
ats.tgt_pitch = 3;
ats.dPitch = 1e-2;
print (ats.tgt_pitch);
debug.dump(ats);
ats.tgt_roll = 30;
print (ats.tgt_roll);


# 1. Set a target roll
fSim.state.tgt_roll = 30.0;

# 2. Manually execute one physics tick
fSim.run_flight_physics("AI_F15");

# 3. Check what changed in the state object
print("Current Roll: " ~ fSim.state.roll);
print("Target Roll:  " ~ fSim.state.tgt_roll);
print("Computed dHdg:" ~ fSim.state.dHdg);
print("Current Hdg:  " ~ fSim.state.hdg);


# 1. Force a target heading offset so update_roll_target has a reason to bank
fSim.state.tgt_heading = 90.0;

# 2. Manually step the physics function a few times to let it roll and turn
fSim.run_flight_physics("AI_F15");
fSim.run_flight_physics("AI_F15");
fSim.run_flight_physics("AI_F15");

# 3. Check the results
print("Current Roll:  " ~ fSim.state.roll);
print("Target Roll:   " ~ fSim.state.tgt_roll);
print("Computed dHdg: " ~ fSim.state.dHdg);
print("Current Hdg:   " ~ fSim.state.hdg);

fSim.state.tgt_altitude_ft = 3500;
fSim.state.tgt_heading = 10;
fSim.state.tgt_pitch = 0;
fSim.state.tgt_roll = 0;
fSim.state.tgt_vs = 0;
fSim.state.tgt_speed = 300;

# 2. Manually step the physics function a few times to let it roll and turn
fSim.run_flight_physics("AI_F15");
fSim.run_flight_physics("AI_F15");
fSim.run_flight_physics("AI_F15");

# 3. Check the results
print("Current Pitch:  " ~ fSim.state.pitch);
print("Target Pitch:   " ~ fSim.state.tgt_pitch);
print("Computed dAlt: " ~ fSim.state.dAlt);
print("Current Alt:   " ~ fSim.state.alt_ft);

var monitorValues = func(count) {
    print(sprintf("Current Roll: %.2f deg rollNodeValue: %.2f dRoll: %.2f heading: %.2f tgt-heading: %.2f",
    fSim.state.roll,
    getprop("AI_F15/orientation/roll-deg"),
    fSim.state.dRoll,
    getprop("AI_F15/orientation/true-heading-deg"),
    fSim.state.tgt_heading
    ));
    count += 1;
    if (count < 10) 
    {
        settimer(func {monitorValues(count); }, 0.5);
    }
};

# 1. Force a target heading offset so update_roll_target has a reason to bank
print("Target heading:  " ~ fSim.state.tgt_heading);
fSim.state.tgt_heading -= 20.0;
print("Target heading:  " ~ fSim.state.tgt_heading);
monitorValues(0);


# --- Example Console Commands You Can Run Anytime ---
# 1. Turn to heading 25 deg and climb to 4,000 ft with full military power:
 fSim.fS.set_targets(025.0, 4000.0, 0.95);
#  hdg = nil, alt = nil, thr = nil

# 2. Check current targets vs actual state:
fSim.fS.get_state();

fSim.start_loop(fSim.fS.state);                                   # defaults: 220 m/s, 4 g at the bottom


fSim.fS.state.manoeuvre_opts = {
    # loop
        entry_speed: 200.0,           # m/s
        n_bottom:    4.0,             # design load factor at the bottom
        exit_deg:    3.0,             # hand back to normal control this far from 360
        floor_ft:    ,
    # immelmann
        roll_lead_deg: 20.0,
        direction: "left",            # "right"/"left", default = the shorter way to inverted
        roll_rate: 90.0,
    # aileron_roll
        immediate: 0,                 # 1 skip entry phase, start the roll at once from any attitude, e.g. a banked turn
    # split_s
        n_pull: 4.0,                  # g, default 4
        ground_ft: 0,                 # default 0
        clearance_ft: 1000.0,         # default 1000
        onset: 6,                     # g/s, default 6
        force: 0,                     # 1 to force manoeuvre even when too close to ground
};
debug.dump(fSim.fS.state.manoeuvre_opts);

fSim.fS.state.manoeuvre = nil;

print(
    fSim.fS.state.time,
    fSim.fS.state.dTime,
    fSim.fS.state.tNode
);

fSim.fS.prof.enable = 1;
fSim.fS.prof.start();
fSim.fS.prof.stop();

fSim.fS.prof.report();


# ==============================================================================
# FlightGear Nasal Speed Test: getprop() vs Node Handle Lookup
# ==============================================================================

var run_property_speed_test = func(iterations = 100000) {
    print(sprintf("\n--- Starting Property Lookup Speed Test (%d iterations) ---", iterations));

    var modelName = "/fkdr1";
    var path = modelName ~ "/engines/engine[0]/rpm";
    
    # --------------------------------------------------------------------------
    # Test 1: getprop() Lookup
    # --------------------------------------------------------------------------
    var start_time = systime();
    for (var i = 0; i < iterations; i += 1) {
        var val = getprop(path);
    }
    var elapsed_getprop = systime() - start_time;
    print(sprintf("1. getprop(path) : %.4f seconds", elapsed_getprop));

    # --------------------------------------------------------------------------
    # Test 2: Node Handle Lookup (.getValue())
    # --------------------------------------------------------------------------
    var node = props.globals.getNode(path, 1);
    
    start_time = systime();
    for (var i = 0; i < iterations; i += 1) {
        var val = node.getValue();
    }
    var elapsed_node = systime() - start_time;
    print(sprintf("2. node.getValue(): %.4f seconds", elapsed_node));

    # --------------------------------------------------------------------------
    # Summary
    # --------------------------------------------------------------------------
    if (elapsed_node > 0) {
        var ratio = elapsed_getprop / elapsed_node;
        print(sprintf("--> Cached node access is %.2fx faster than getprop().\n", ratio));
    }
};

run_property_speed_test();




# ==============================================================================
# FlightGear Nasal Speed Test: setprop() vs Node Handle Lookup
# ==============================================================================

var run_property_speed_test = func(iterations = 100000) {
    print(sprintf("\n--- Starting Property Lookup Speed Test (%d iterations) ---", iterations));

    var modelName = "/fkdr1";
    var path = modelName ~ "/engines/engine[0]/rpm";
    
    # --------------------------------------------------------------------------
    # Test 1: setprop() Lookup
    # --------------------------------------------------------------------------
    var start_time = systime();
    for (var i = 0; i < iterations; i += 1) {
        setprop(path, 1200.0);
    }
    var elapsed_getprop = systime() - start_time;
    print(sprintf("1. setprop(path) : %.4f seconds", elapsed_getprop));

    # --------------------------------------------------------------------------
    # Test 2: Node Handle Lookup (.setValue())
    # --------------------------------------------------------------------------
    var node = props.globals.getNode(path, 1);
    
    start_time = systime();
    for (var i = 0; i < iterations; i += 1) {
        node.setDoubleValue(1200.0);
    }
    var elapsed_node = systime() - start_time;
    print(sprintf("2. node.setValue(): %.4f seconds", elapsed_node));

    # --------------------------------------------------------------------------
    # Summary
    # --------------------------------------------------------------------------
    if (elapsed_node > 0) {
        var ratio = elapsed_getprop / elapsed_node;
        print(sprintf("--> Cached node write is %.2fx faster than setprop().\n", ratio));
    }
};

run_property_speed_test();


# ==============================================================================
# FlightGear Nasal Speed Test: scratch node vs FG node
# ==============================================================================

var run_property_speed_test = func(iterations = 100000) {
    print(sprintf("\n--- Starting Property Lookup Speed Test (%d iterations) ---", iterations));

    var modelName = "/fkdr1";
    var path = modelName ~ "/orientation/roll-deg";
    var scratchPath = modelName ~ "/scratch";
    
    # --------------------------------------------------------------------------
    # Test 1: Node Handle Lookup 
    # --------------------------------------------------------------------------
    var node = props.globals.getNode(path, 1);
    
    start_time = systime();
    for (var i = 0; i < iterations; i += 1) {
        var val = node.getValue();
    }
    var elapsed_node = systime() - start_time;
    print(sprintf("1. node.getValue(): %.4f seconds", elapsed_node));
    # --------------------------------------------------------------------------
    # Test 2: Scratch Node Handle Lookup 
    # --------------------------------------------------------------------------
    var node = props.globals.getNode(scratchPath, 1);
    node.setDoubleValue(1e-7);


    
    start_time = systime();
    for (var i = 0; i < iterations; i += 1) {
        var val = node.getValue();
    }
    var elapsed_scratchNode = systime() - start_time;
    print(sprintf("2. scratchNode.getValue(): %.4f seconds", elapsed_scratchNode));

    # --------------------------------------------------------------------------
    # Summary
    # --------------------------------------------------------------------------
    if (elapsed_node > 0) {
        var ratio = elapsed_scratchNode / elapsed_node;
        print(sprintf("--> time for scratchNode node access is %.2fx time for node access.\n", ratio));
    }
};

run_property_speed_test();

var run_property_speed_test = func(iterations = 100000) {
    print(sprintf("\n--- Starting Property Lookup Speed Test (%d iterations) ---", iterations));

    var modelName = "/fkdr1";
    # var path = modelName ~ "/orientation/roll-deg";
    var path = modelName ~ "/engines/engine[0]/rpm";

    var scratchPath = modelName ~ "/scratch";
    
    # --------------------------------------------------------------------------
    # Test 1: Node Handle Write 
    # --------------------------------------------------------------------------
    var node = props.globals.getNode(path, 1);
    
    start_time = systime();
    for (var i = 0; i < iterations; i += 1) {
        node.setDoubleValue(1200);
    }
    var elapsed_node = systime() - start_time;
    print(sprintf("1. node.setValue(): %.4f seconds", elapsed_node));
    # --------------------------------------------------------------------------
    # Test 2: Scratch Node Handle Write 
    # --------------------------------------------------------------------------
    var node = props.globals.getNode(scratchPath, 1);


    
    start_time = systime();
    for (var i = 0; i < iterations; i += 1) {
        node.setDoubleValue(1200);
    }
    var elapsed_scratchNode = systime() - start_time;
    print(sprintf("2. scratchNode.setValue(): %.4f seconds", elapsed_scratchNode));

    # --------------------------------------------------------------------------
    # Summary
    # --------------------------------------------------------------------------
    if (elapsed_node > 0) {
        var ratio = elapsed_scratchNode / elapsed_node;
        print(sprintf("--> time for scratchNode node write is %.2fx time for node write.\n", ratio));
    }
};

run_property_speed_test();


var bench = func(node, n = 3000) {
    # 'node' is already passed as a parameter, so use it directly
    var v = node.getValue() or 0.0;
    
    var t0 = systime();
    for (var i = 0; i < n; i += 1) {
        node.setDoubleValue(v);
    }
    var t1 = systime();
    
    for (var i = 0; i < n; i += 1) {
        var x = node.getValue();
    }
    var t2 = systime();
    
    print(sprintf("%-40s set %.2f us  get %.2f us", node.getPath(), 1e6 * (t1 - t0) / n, 1e6 * (t2 - t1) / n));
};

var myModelName = "/fkdr1";

var nodes = {
    latNode:    props.globals.getNode(myModelName ~ "/position/latitude-deg", 1),
    lonNode:    props.globals.getNode(myModelName ~ "/position/longitude-deg", 1),
    altNode:    props.globals.getNode(myModelName ~ "/position/altitude-ft", 1),
    hdgNode:    props.globals.getNode(myModelName ~ "/orientation/true-heading-deg", 1),
    pitchNode:  props.globals.getNode(myModelName ~ "/orientation/pitch-deg", 1),
    rollNode:   props.globals.getNode(myModelName ~ "/orientation/roll-deg", 1), # Fixed missing quote
    speedNode:  props.globals.getNode(myModelName ~ "/velocities/true-airspeed-kts", 1),
    engineNode: props.globals.getNode(myModelName ~ "/engines/engine[0]/rpm", 1),
};

foreach (var k; keys(nodes)) {
    var node = nodes[k];
    bench(node, 3000);
}

print(typeof(acrobatics));
debug.dump(fSim.predict_loop_top(fSim.fS.state, 45.0, 4.5, PI - 0.35));

print(contains(globals, "predict_immelmann_top"));
print(contains(globals, "acrobatics"));
print(contains(globals.acrobatics, "predict_immelmann_top"));
debug.dump(globals.acrobatics);

debug.dump(fSim.fS.state.perf);
debug.dump(fSim.fS.state);

print(fSim.v_stall_1g(fSim.fS.state));

fSim.fS.state.manoeuvre = {phase: "climb"};


fSim.fS.state.manoeuvre = nil;
fSim.fS.state.monitor = 1;
fSim.monitorValues(0, 0.5, 500);

fSim.fS.state.manoeuvre["phase"] = nil;
if (fSim.fS.state["manoeuvre"] != nil) var msg = fSim.fS.state.manoeuvre["phase"] else var msg = "";
print (msg);

var self = fSim.fS.state;
print("CLIMB_K_GAMMA = ", fSim.CLIMB_K_GAMMA, " CLIMB_A_MAX = ", fSim.CLIMB_A_MAX, " CLIMB_K_SPEED = ", fSim.CLIMB_K_SPEED);
print("climb speed = ", fSim.climb_speed(self), " stall speed = ", fSim.v_stall_1g(self));
debug.dump(self.climb_cache);

var self = fSim.fS.state;
self.perf.v_climb = 80;
# --- Example Console Commands You Can Run Anytime ---
# 1. Turn to heading 50 deg and climb to 4,000 ft with full military power:
 fSim.fS.set_targets(130.0, 2950.0, 1);
#  hdg = nil, alt = nil, thr = nil

# 2. Check current targets vs actual state:
fSim.fS.get_state();

debug.dump(fSim.fS.state);

fSim.start_climb(fSim.fS.state, 
    { 
        schedule: "max_rate",
        alt_ft: 13500.0,
    });


fSim.fS.state.manoeuvre_opts = {pullout_agl_ft: 4000, ground_ft: 0};
setprop("/ju87/controls/manoeuvres/dive", 1);

var targetHash = {
lat: 43.436, 
lon: 5.217, 
alt_ft: 74, 
hdg: 0, 
spd_kt: 0,
};

fSim.release_projectile(fSim.fS.state, nil, fSim.make_target(targetHash));
fSim.release_projectile(fSim.fS.state, nil, fSim.make_target("ai/models/ship[0]"));


# Testing in the simulator (proposal)

# Setup: fly over the sea or flat ground and use ground_ft. Set the options from the Nasal console with fS.state.manoeuvre_opts = {pullout_agl_ft: 4000, ground_ft: 0};, then trigger with setprop("/ju87/controls/manoeuvres/dive", 1);.
# Step 1, refusals: try a dive that should be refused, such as pullout_agl_ft: 1000. You should get a "Dive prediction … REFUSED" line and no dive.
# Step 2, high pull-out: dive from 10,000 ft AGL with the pull-out at 4,000 ft. The expected figures are in dive_v0.6.txt: 148150 m/s at pull-out, a 6.3 g peak and a base near 3,000 ft.
# Step 3, default dive: repeat with the default 2,000 ft pull-out. A base within about 100 ft of the bench's 915 ft is a pass; a larger difference points at timing or animation.
# Step 4, tick length: divetest_v0.6_dt016.nas repeats the tests with 0.16 s ticks. That run gives a base of 979 ft and 6.4 g.
# Step 5, the log: use the monitor log to check phase changes, the brake value 0 to 1 and back over 1 s, and the load. The brake value is state.brake, but nothing animates the brakes on the model yet.
# Step 6, other aircraft: confirm the other three refuse with the "no terminal_speed_mps" message.

# 2)
var t = fSim.make_target("/ai/models/ship[0]");
debug.dump(fSim.target_state(t));
debug.dump(fSim.check_target(t));
# 3)
fSim.start_dive(fSim.fS.state, {target: "/ai/models/ship[0]", preview: 1});
# 4)
var p = fSim.own_position(fSim.fS.state);
var ll = fSim.lat_lon_at(p.lat, p.lon, 0, 5000);
fSim.start_manoeuvre("/ju87", fSim.fS.state, "dive", {target: {lat: ll.lat, lon: ll.lon, alt_ft: 0, hdg: 0, spd_kt: 0}});


fSim.start_dive(fSim.fS.state, {target: "/ai/models/ship[0]"});

fSim.run_series("dive", fSim.series_cases("dive_angle_deg", [50, 60, 70], {pullout_agl_ft: 2000}));
fSim.run_series("dive", fSim.series_cases("pullout_agl_ft", [2000, 2200, 2400], {dive_angle_deg: 70}));
fSim.run_series("dive", fSim.series_cases("pullout_agl_ft", [2000, 2200, 2400, 2800], {dive_angle_deg: 70, target: "/ai/models/ship[0]"}));


#CLAUDE+ The line: a reference (hash { lat, lon, alt_ft, hdg, spd_kt } or an AI property path such as "/ai/models/carrier[0]": fixed if its
#CLAUDE+ speed is 0, otherwise dead-reckoned), an inbound course, a glide angle and a gate. Everything is worked in the frame of the
#CLAUDE+ reference, so a moving reference only changes the closing speed and adds a crab angle.
#CLAUDE+   x   distance along the course from the reference (negative before it); the gate is at x = -gate_m
#CLAUDE+   xt  cross-track error, positive to the right of the course;  dtg = distance to the gate along the course
#CLAUDE+
#CLAUDE+ Phases: 0 check (start_approach: is the line reachable in time?) -> 1 intercept (turn onto the line, capture the height) ->
#CLAUDE+         2 track (inside the funnel, which narrows towards the gate) -> gate (entry conditions checked) -> hand-over to then, or cruise.
#CLAUDE+ Abort (reference lost, not closing, no longer reachable, left the funnel, too slow, gate conditions not met, timeout): on_abort =
#CLAUDE+ "goaround" (default: full power, climb on the course to the safe height, then cruise), "cruise" (hand back now) or a function(self, m, reason).
#CLAUDE+ What follows an abort (reposition, a second attempt) is left to later versions: m.attempt and m.max_attempts are already there.
#CLAUDE+ The result is left in state.last_approach { outcome ("gate" | "abort"), reason, phase, t, dtg, xt, dh_ft, dv, dpsi, gamma, roll, attempt }.
#CLAUDE+
#CLAUDE+ start_approach(self, opts). opts:
#CLAUDE+   ref (required), course_deg (default: the bearing to the reference, i.e. straight in), course_rel (1: course relative to the reference heading),
#CLAUDE+   glide_deg (0 = level; positive: the path descends towards the reference), gate_m (distance before the reference where the approach ends, 0),
#CLAUDE+   gate_dh_ft (gate height above the reference; default: the glide path height, or for a level line the present height above it) or gate_alt_ft (MSL),
#CLAUDE+   speed_mps / speed_kt (default perf lineup_speed_mps, else the present speed; never below 1.25 x the 1 g stall speed),
#CLAUDE+   then (name of the manoeuvre to start at the gate) with then_opts, on_abort, ga_margin_ft (default perf goaround_margin_ft, else 1000),
#CLAUDE+   gate_xt_m, gate_dh_tol_ft, gate_hdg_deg (override the gate tolerances), force (1 = skip the phase 0 check), preview (1 = print it and stop).


var lineup_ref = "/ai/models/ship[0]";

var lineup_opts = {
    ref: lineup_ref, 
    course_deg: 180,
    course_rel: 1, # relative to the reference heading
    glide_deg: 3.0,
    gate_m: 1000,
    gate_dh_ft: 500,
    speed_mps: 200,
    then: "climb",
    then_opts: {alt_ft: 2000, schedule: "max_rate"},
    on_abort: "goaround",
    ga_margin_ft: 1000,
    # gate_xt_m: 10,
    # gate_dh_tol_ft: 20,
    # gate_hdg_deg: 5,
};

fSim.start_lineup(fSim.fS.state, lineup_opts);


var lineup_ref = "/ai/models/ship[0]";
# lineup_tests.v1_gate_abort_ship();    #     the ship and your options, but a gate heading tolerance that can never be met: ABORT at the gate, default go-around
# lineup_tests.v2_abort_cruise_ship();    #   the same, on_abort "cruise": handed back at once, no climb
# lineup_tests.v3_abort_handler_ship();    #  the same, on_abort = a function that starts a max-rate climb itself
# lineup_tests.v4_reference_lost();    #      the reference is switched off 20 s into the lineup: ABORT "reference was lost", go-around
# lineup_tests.v5_ship_turns();    #          a moving reference turns 25 deg, the line turns with it (course_rel): the aircraft intercepts again, and aborts when too little time is left, then go-around
# lineup_tests.v5b_small_turn();    #         the same reference turns 10 deg: the aircraft intercepts again and reaches the gate
# lineup_tests.v6_not_established();    #     forced start from a bad position (offset line, little distance): ABORT "not established", go-around
# lineup_tests.v7_entry_speed();    #         a successor dive needs 1.3 x stall speed, the lineup flies 1.25 x: ABORT at the gate on speed
# lineup_tests.v8_refused_preview();    #     phase 0 only (preview): reference behind, reference outrunning the aircraft, a line that is too close
# lineup_tests.v9_fast_ref_join(lineup_ref);   # join astern of a faster moving object (path = an AI aircraft such as "/ai/models/aircraft[0]"; default: a test reference at 250 kt)

fSim.run_series("dive", fSim.series_cases("pullout_agl_ft", [2000, 2200, 2400, 2800], {dive_angle_deg: 70, reference: "/ai/models/ship[0]"}));
fSim.start_climb(fSim.fS.state, 
    { 
        schedule: "max_rate",
        alt_ft: 10050.0,
    });
fSim.release_projectile(fSim.fS.state, nil, fSim.make_target("ai/models/ship[0]"));
fSim.fS.prof.stop();
fSim.fS.prof.start();
fSim.fS.state.manoeuvre = nil;
fSim.fS.state.manoeuvre_opts = {
    # loop
        entry_speed: 145.0,           # m/s
        n_bottom:    4.5,             # design load factor at the bottom
        exit_deg:    3.0,             # hand back to normal control this far from 360
        floor_ft:    ,
    # immelmann
        roll_lead_deg: 20.0,
        direction: "right",            # "right"/"left", default = the shorter way to inverted
        roll_rate: 90.0,
    # aileron_roll
        immediate: 0,                 # 1 skip entry phase, start the roll at once from any attitude, e.g. a banked turn
    # split_s
        n_pull: 4.0,                  # g, default 4
        ground_ft: 0,                 # default 0
        clearance_ft: 1000.0,         # default 1000
        onset: 6,                     # g/s, default 6
        force: 0,                     # 1 to force manoeuvre even when too close to ground
};
debug.dump(fSim.fS.state.manoeuvre_opts);

# --- Example Console Commands You Can Run Anytime ---
# 1. Turn to heading 25 deg and climb to 4,000 ft with full military power:
 fSim.fS.set_targets(025.0, 2000.0, 1);
#  hdg = nil, alt = nil, thr = nil

# 2. Check current targets vs actual state:
fSim.fS.get_state();

fSim.test_reposition();          # all nine cases
fSim.test_reposition([3, 5]);    # only the cases you list


fSim.DIVE_PRED_DT_MIN = 0.05;
fSim.DIVE_PRED_ADAPTIVE = 1;
fSim.test_predict_dive();

fSim.DIVE_PRED_ADAPTIVE = 1;
fSim.fS.prof.start();
fSim.run_series("dive", fSim.series_cases("dive_angle_deg", [50, 60, 70, 80], {pullout_agl_ft: 2000, reference: "/ai/models/ship[0]"}));
fSim.fS.prof.stop();


=======================================

# fSim.runway_info("LFML");                    # runways, landing scores from here, speeds for this profile
# fSim.test_accel_stop({ icao: "LFML" });      # full throttle to Vr, then brake to a stop
# fSim.test_touchdown({ icao: "LFML" });       # 2 m/s descent with no flare, touchdown, roll-out
# fSim.test_touchdown({ icao: "LFML", sink_mps: 4 });   # should report a hard landing

=======================================


fSim.fS.state.monitor = 1;
fSim.takeoff({ icao: "LFML", runway: "31R", alt_ft: 3000 });
# fSim.takeoff({ icao: "LFML", runway: "31R", preview: 1 });   # print the phase 0 check only
# fSim.takeoff({ icao: "LFML", runway: "13R", flaps: 0 });     # shorter runway, no flap

=======================================


fSim.runway_info("LFLJ");                    # runways, landing scores from here, speeds for this profile
fSim.fS.state.monitor = 1;
fSim.takeoff({ icao: "LFML", runway: "31R", alt_ft: 3000 });
# fSim.takeoff({ icao: "LFML", runway: "31R", preview: 1 });   # print the phase 0 check only
# fSim.takeoff({ icao: "LFML", runway: "13R", flaps: 0 });     # shorter runway, no flap


=======================================

fSim.perf_check();

=======================================

fSim.fS.state.monitor = 1;
# fSim.test_landing({ icao: "LFML", runway: "31R" });
# fSim.takeoff({ place: 0 });


=======================================
fSim.camera_track("full");

=======================================

fSim.fS.state.monitor = 1;
fSim.test_landing_aborts();

=======================================

fSim.test_reposition();
fSim.test_lineup_mc(30, 1);


=======================================
fSim.fS.state.monitor = 1;
# fSim.run_series("dive", fSim.series_cases("dive_angle_deg", [50, 60, 70], {pullout_agl_ft: 2000}));
# fSim.run_series("dive", fSim.series_cases("pullout_agl_ft", [2000, 2200, 2400], {dive_angle_deg: 70}));
# fSim.run_series("dive", fSim.series_cases("pullout_agl_ft", [2000, 2200, 2400, 2800], {dive_angle_deg: 70, target: "/ai/models/ship[0]"}));


=======================================
Tests to run on 0.8.2.9

fSim.fS.state.monitor = 1;
fSim.takeoff({ icao: "LFML", runway: "31R", alt_ft: 2000 });
Expect:
no Load 0.0x rows in the roll;
lift-off after rotation, near 45 m/s at a positive pitch;
peak load about 1.2 g.
fSim.test_lineup_mc(30, 1, { only: [11, 30], monitor_rows: 600 }), for the 1.7 g low-start cases.


=======================================

# fSim.run_series("dive", fSim.series_cases("dive_angle_deg", [50, 60, 70], {pullout_agl_ft: 2000}));
# fSim.run_series("dive", fSim.series_cases("pullout_agl_ft", [2000, 2200, 2400], {dive_angle_deg: 70}));
fSim.run_series("dive", fSim.series_cases("pullout_agl_ft", [2000, 2200, 2400, 2800], {dive_angle_deg: 70, target: "/ai/models/ship[0]"}));

=======================================
fSim.test_carrier_landing();
=======================================
fSim.start_lineup(fSim.fS.state, {
    ref: "/ai/models/carrier[0]", 
    course_deg: 180,
    course_rel: 1, # relative to the reference heading
    glide_deg: 3.0,
    gate_m: 1000,
    gate_dh_ft: 500,
    speed_mps: 200,
    then: "climb",
    then_opts: {alt_ft: 2000, schedule: "max_rate"},
    on_abort: "goaround",
    ga_margin_ft: 1000,
});

=======================================
fSim.fS.state.monitor = 1;
fSim.test_carrier_landing({ai: 1, monitor_rows: 1000,});
# fSim.landing({ carrier: "clemenceau" });     # the scenario carrier

=======================================


# fSim.set_wind(from_deg, kt);
fSim.set_wind(90, 30);

fSim.wind_compare();

props.dump(props.globals.getNode("/environment/config/presets"));
=======================================
print("alt_ft = ", fSim.fS.state.alt_ft);
props.dump(props.globals.getNode("/environment/config/presets"));

=======================================

BASH FOR Harnesscd ~/Downloads


cd ~/Downloads && unzip -o fSim_harness.zip
cd fSim_harness
./run_all.sh "/home/michael-wilkinson/Desktop/Bombable 5.0/Bombable/Nasal/fSim.nas" --quiet

print(fSim.WIND["auto"]);


=======================================
# --- Example Console Commands You Can Run Anytime ---
# 1. Turn to heading 25 deg and climb to 4,000 ft with full military power:
 fSim.fS.set_targets(180.0, 1500.0, 0.3);
#  hdg = nil, alt = nil, thr = nil

# 2. Check current targets vs actual state:
fSim.fS.get_state();
=======================================

fSim.set_turbulence(0.5);
fSim.wind_compare();

=======================================
# fSim.set_turbulence(0.5);
# fSim.wind_compare();
# fSim.set_sea(kt, from_deg) sets the sea's own wind; fSim.set_sea(nil)
fSim.set_sea(20, 90); # sets the sea's own wind
# fSim.set_sea(nil);
fSim.sea_info(); # prints the sea and the carrier's motion


fSim.test_curved_carrier_landing({ ship_kt: 20, ship_hdg: 0 });
fSim.test_curved_carrier_landing({ carrier: "illustrious" });     # the scenario carrier

fSim.start_manoeuvre(fSim.modelName, fSim.fS.state, "curve", {});

=======================================

# fSim.takeoff({ carrier: 1 });                          # free run, 120 m from the bow
# fSim.takeoff({ carrier: 1, spot_m: 150, flaps: 0.3 });
# fSim.takeoff({ carrier: 1, catapult: 1 });

=======================================

# fSim.fS.state.monitor = nil;
# fSim.fS.state.monitor = 1;
# fSim.monitorValues(0, 100, 0.2);

=======================================

# fSim.switch_aircraft("/seafireIII");
# fSim.switch_aircraft("/ju87");
# fSim.switch_aircraft("/F15");
# fSim.switch_aircraft("/spitfireXVI");
# fSim.switch_aircraft("/fkdr1");
# fSim.switch_aircraft("/edge540");
# fSim.switch_aircraft("/mosquitoFBVI");
# fSim.switch_aircraft("/CL415");
# fSim.switch_aircraft("/F35C");


=======================================

var myHash = {
entry_speed: ,
helix_deg: ,
direction: ,
};

fSim.start_barrel_roll(fSim.fS.state, opts = myHash);

=======================================

parsexml("/home/michael-wilkinson/Downloads/Sognefjord.gpx", func(n, a) { if (n == "trkpt") print(a.lat, " ", a.lon); }, nil, nil, nil);

fSim.course_load("Courses/Marseilles.gpx", { alt_ft: 1000, speed_kt: 220 });
fSim.course_load("Courses/Rognac.gpx", { speed_kt: 170 });
fSim.course_load("Courses/Sognefjord.gpx", { simplify_m: 0, speed_kt: 195 });
fSim.course_load("Courses/TourDelEtangDeBerre.gpx", { loop: 1, speed_kt: 285 });

fSim.course_load("courses/Rognac.gpx", { alt_ft: 2000, speed_kt: 250 });
fSim.fly_course("Rognac");        
# looped courses: 

fSim.course_load("Courses/TourDelEtangDeBerre.gpx", { loop: 1, speed_kt: 285 });
fSim.fly_course("TourDelEtangDeBerre", { laps: 3 });
fSim.course_load("Courses/square_loop.gpx", { alt_ft: 1500, speed_kt: 200, loop: 1, name: "square" });
fSim.fly_course("square", { laps: 3 });

fSim.course_load("Courses/square_loop.gpx", { alt_ft: 1300, points: { 3: { alt_ft: 2500, alt_ref: "agl" } } });
fSim.course_load("Courses/square_loop.gpx", { alt_ft: 1300, points: { 3: { alt_ft: 1500, alt_ref: "agl" }, 1: { alt_ft: 1000, alt_ref: "agl" } } });
fSim.fly_course("Square loop", { laps: 1 });

=======================================
var c = fSim.race_load("./Courses/race_test.gpx", { speed_kt: 180 });
fSim.race_info("Berre race");
# fSim.race_clear();

# fSim.race_load(path, opts)
# fSim.race_clear()
=======================================
# race_load takes opts.w, which sets the gap for every gate.
# fSim.race_clear();
# fSim.race_load("./Courses/race_test.gpx", { speed_kt: 180, w: 16.0 });
# fSim.fly_race("Berre race", { laps: 2 });

# Whether 20 Hz runs smoothly on your machine. If not, try 
fly_race("Berre race", { tick_s: 0.1 });


=======================================
# Putting roll and pitch back on the camera. The switch already exists from 0.8.2. In the Nasal console:

fSim.camera_track("full");
fSim.camera_track("heading");


=======================================
# fSim.camera_track("full");
# fSim.camera_track("heading");
# fSim.camera_track("head");
# fSim.camera_track("head", 0.5, 0.4);
# fSim.fly_race("Berre race", { laps: 2, camera: "head" });


=======================================
fSim.race_load("./Courses/race_test_hh.gpx", { speed_kt: 180 });
fSim.fly_race("Berre hammerhead", { laps: 1, camera: "head" });


=======================================
fSim.race_load("./Courses/race_test_kq.gpx", { speed_kt: 180 });
fSim.fly_race("Berre knife", { laps: 1, camera: "head" });

=======================================
fSim.landing({ icao: "LFML", runway: "31R" });
fSim.landing({ icao: "LFML", runway: "31R", glide_deg: 3.5, aim_m: 400, preview: 1 });
fSim.start_manoeuvre(fSim.modelName, fSim.fS.state, "land", { icao: "LFML", runway: "31R" });

=======================================
# watch for console
var w = maketimer(1, func { var p = "/edge540"; print(sprintf("WATCH fps %.0f dt %.4f lat %s lon %s alt %s hdg %s pit %s roll %s",
    getprop("/sim/frame-rate") or 0, getprop("/sim/time/delta-realtime-sec") or 0, getprop(p ~ "/position/latitude-deg"),
    getprop(p ~ "/position/longitude-deg"), getprop(p ~ "/position/altitude-ft"), getprop(p ~ "/orientation/true-heading-deg"),
    getprop(p ~ "/orientation/pitch-deg"), getprop(p ~ "/orientation/roll-deg"))); }); w.start();

=======================================
# runway profiler
var a = [43.42727, 5.22846]; var b = [43.44921, 5.19735];
for (var i = 0; i <= 14; i += 1) { var f = i / 14; var la = a[0] + f * (b[0] - a[0]); var lo = a[1] + f * (b[1] - a[1]);
    var g = geodinfo(la, lo); print(sprintf("PROFILE %4.0f m  scenery %s ft  line %.1f ft", f * 3501,
    (g == nil) ? "nil" : sprintf("%.1f", g[0] * 3.28084), 71.05 + f * (0.98 - 71.05))); }


=======================================
abu_dhabi          24.4800    54.3300  Abu Dhabi, Corniche                      UAE          2005-2010, 2014-2019
barcelona          41.3930     2.2050  Barcelona, off Bogatell beach            Spain        2006, 2009
berlin             52.4730    13.4030  Berlin, Tempelhof Airport                Germany      2006
budapest           47.5065    19.0430  Budapest, Danube                         Hungary      2003-2010, 2015, 2017, 2018  course budapest.gpx
cannes             43.5470     7.0280  Cannes, the bay                          France       2018
cashel             52.5200    -7.8906  Rock of Cashel                           Ireland      2005
chiba              35.6440   140.0360  Chiba, Makuhari beach                    Japan        2015-2019
detroit            42.3270   -83.0420  Detroit River, Detroit                   USA          2008
fort_worth         33.0372   -97.2811  Fort Worth, Texas Motor Speedway         USA          2014, 2015, 2018
gdynia             54.5200    18.5600  Gdynia                                   Poland       2014
indianapolis       39.7950   -86.2350  Indianapolis Motor Speedway              USA          2016-2018
interlaken         46.6760     7.8790  Interlaken airfield                      Switzerland  2007
istanbul           41.0250    28.9650  Istanbul, Golden Horn                    Turkey       2006, 2007
kazan              55.7981    49.0928  Kazan, Kazanka River                     Russia       2017-2019
kemble             51.6681    -2.0569  Kemble, Cotswold Airport                 UK           2004
las_vegas          36.2723  -115.0110  Las Vegas Motor Speedway                 USA          2014, 2015
lausitz            51.5325    13.9250  Lausitz, EuroSpeedway                    Germany      2010, 2016, 2017
london             51.5030     0.0050  London, Thames by the O2                 UK           2007, 2008
longleat           51.1862    -2.2765  Longleat                                 UK           2005, 2006
monument_valley    36.9830  -110.1000  Monument Valley                          USA          2007
new_york           40.7050   -74.0280  New York, Hudson                         USA          2010
perth             -31.9620   115.8660  Perth, Swan River                        Australia    2006-2008, 2010
porto              41.1430    -8.6200  Porto / Gaia, Douro                      Portugal     2007-2009, 2017
putrajaya           2.9350   101.6950  Putrajaya, lake                          Malaysia     2014
reno               39.6680  -119.8756  Reno, Stead                              USA          2004
rio               -22.9450   -43.1750  Rio de Janeiro, Botafogo                 Brazil       2007, 2010
rotterdam          51.9075     4.4880  Rotterdam, Maas                          Netherlands  2005, 2008
rovinj             45.0800    13.6350  Rovinj                                   Croatia      2014, 2015
san_diego          32.7160  -117.1780  San Diego Bay                            USA          2007-2009, 2017
san_francisco      37.8080  -122.4480  San Francisco Bay, off the Marina        USA          2005, 2006
st_petersburg      59.9470    30.3150  St Petersburg, Neva                      Russia       2006
wiener_neustadt    47.8430    16.2600  Wiener Neustadt Ost airfield             Austria      2018
windsor            42.3190   -83.0350  Detroit River, Windsor                   Canada       2009, 2010
zamardi            46.8920    17.9500  Zamardi, Lake Balaton                    Hungary      2019
zeltweg            47.2197    14.7647  Zeltweg / Spielberg, Red Bull Ring       Austria      2003, 2005, 2014-2016
abu_dhabi          24.4800    54.3300  Abu Dhabi, Corniche                      UAE          2005-2010, 2014-2019
barcelona          41.3930     2.2050  Barcelona, off Bogatell beach            Spain        2006, 2009
berlin             52.4730    13.4030  Berlin, Tempelhof Airport                Germany      2006
budapest           47.5065    19.0430  Budapest, Danube                         Hungary      2003-2010, 2015, 2017, 2018  course budapest.gpx
cannes             43.5470     7.0280  Cannes, the bay                          France       2018
cashel             52.5200    -7.8906  Rock of Cashel                           Ireland      2005
chiba              35.6440   140.0360  Chiba, Makuhari beach                    Japan        2015-2019
detroit            42.3270   -83.0420  Detroit River, Detroit                   USA          2008
fort_worth         33.0372   -97.2811  Fort Worth, Texas Motor Speedway         USA          2014, 2015, 2018
gdynia             54.5200    18.5600  Gdynia                                   Poland       2014
indianapolis       39.7950   -86.2350  Indianapolis Motor Speedway              USA          2016-2018
interlaken         46.6760     7.8790  Interlaken airfield                      Switzerland  2007
istanbul           41.0250    28.9650  Istanbul, Golden Horn                    Turkey       2006, 2007
kazan              55.7981    49.0928  Kazan, Kazanka River                     Russia       2017-2019
kemble             51.6681    -2.0569  Kemble, Cotswold Airport                 UK           2004
las_vegas          36.2723  -115.0110  Las Vegas Motor Speedway                 USA          2014, 2015
lausitz            51.5325    13.9250  Lausitz, EuroSpeedway                    Germany      2010, 2016, 2017
london             51.5030     0.0050  London, Thames by the O2                 UK           2007, 2008
longleat           51.1862    -2.2765  Longleat                                 UK           2005, 2006
monument_valley    36.9830  -110.1000  Monument Valley                          USA          2007
new_york           40.7050   -74.0280  New York, Hudson                         USA          2010
perth             -31.9620   115.8660  Perth, Swan River                        Australia    2006-2008, 2010
porto              41.1430    -8.6200  Porto / Gaia, Douro                      Portugal     2007-2009, 2017
putrajaya           2.9350   101.6950  Putrajaya, lake                          Malaysia     2014
reno               39.6680  -119.8756  Reno, Stead                              USA          2004
rio               -22.9450   -43.1750  Rio de Janeiro, Botafogo                 Brazil       2007, 2010
rotterdam          51.9075     4.4880  Rotterdam, Maas                          Netherlands  2005, 2008
rovinj             45.0800    13.6350  Rovinj                                   Croatia      2014, 2015
san_diego          32.7160  -117.1780  San Diego Bay                            USA          2007-2009, 2017
san_francisco      37.8080  -122.4480  San Francisco Bay, off the Marina        USA          2005, 2006
st_petersburg      59.9470    30.3150  St Petersburg, Neva                      Russia       2006
wiener_neustadt    47.8430    16.2600  Wiener Neustadt Ost airfield             Austria      2018
windsor            42.3190   -83.0350  Detroit River, Windsor                   Canada       2009, 2010
zamardi            46.8920    17.9500  Zamardi, Lake Balaton                    Hungary      2019
zeltweg            47.2197    14.7647  Zeltweg / Spielberg, Red Bull Ring       Austria      2003, 2005, 2014-2016
abu_dhabi          24.4800    54.3300  Abu Dhabi, Corniche                      UAE          2005-2010, 2014-2019
barcelona          41.3930     2.2050  Barcelona, off Bogatell beach            Spain        2006, 2009
berlin             52.4730    13.4030  Berlin, Tempelhof Airport                Germany      2006
budapest           47.5065    19.0430  Budapest, Danube                         Hungary      2003-2010, 2015, 2017, 2018  course budapest.gpx
cannes             43.5470     7.0280  Cannes, the bay                          France       2018
cashel             52.5200    -7.8906  Rock of Cashel                           Ireland      2005
chiba              35.6440   140.0360  Chiba, Makuhari beach                    Japan        2015-2019
detroit            42.3270   -83.0420  Detroit River, Detroit                   USA          2008
fort_worth         33.0372   -97.2811  Fort Worth, Texas Motor Speedway         USA          2014, 2015, 2018
gdynia             54.5200    18.5600  Gdynia                                   Poland       2014
indianapolis       39.7950   -86.2350  Indianapolis Motor Speedway              USA          2016-2018
interlaken         46.6760     7.8790  Interlaken airfield                      Switzerland  2007
istanbul           41.0250    28.9650  Istanbul, Golden Horn                    Turkey       2006, 2007
kazan              55.7981    49.0928  Kazan, Kazanka River                     Russia       2017-2019
kemble             51.6681    -2.0569  Kemble, Cotswold Airport                 UK           2004
las_vegas          36.2723  -115.0110  Las Vegas Motor Speedway                 USA          2014, 2015
lausitz            51.5325    13.9250  Lausitz, EuroSpeedway                    Germany      2010, 2016, 2017
london             51.5030     0.0050  London, Thames by the O2                 UK           2007, 2008
longleat           51.1862    -2.2765  Longleat                                 UK           2005, 2006
monument_valley    36.9830  -110.1000  Monument Valley                          USA          2007
new_york           40.7050   -74.0280  New York, Hudson                         USA          2010
perth             -31.9620   115.8660  Perth, Swan River                        Australia    2006-2008, 2010
porto              41.1430    -8.6200  Porto / Gaia, Douro                      Portugal     2007-2009, 2017
putrajaya           2.9350   101.6950  Putrajaya, lake                          Malaysia     2014
reno               39.6680  -119.8756  Reno, Stead                              USA          2004
rio               -22.9450   -43.1750  Rio de Janeiro, Botafogo                 Brazil       2007, 2010
rotterdam          51.9075     4.4880  Rotterdam, Maas                          Netherlands  2005, 2008
rovinj             45.0800    13.6350  Rovinj                                   Croatia      2014, 2015
san_diego          32.7160  -117.1780  San Diego Bay                            USA          2007-2009, 2017
san_francisco      37.8080  -122.4480  San Francisco Bay, off the Marina        USA          2005, 2006
wiener_neustadt    47.8430    16.2600  Wiener Neustadt Ost airfield             Austria      2018
windsor            42.3190   -83.0350  Detroit River, Windsor                   Canada       2009, 2010
zamardi            46.8920    17.9500  Zamardi, Lake Balaton                    Hungary      2019
zeltweg            47.2197    14.7647  Zeltweg / Spielberg, Red Bull Ring       Austria      2003, 2005, 2014-2016


=======================================

# fSim.venues();                                          # the list, with coordinates
# fSim.venue_go("budapest");                              # UFO direct
# fSim.venue_go("interlaken");                              # UFO direct
# fSim.venue_go("porto");                              # UFO direct
# fSim.venue_go("perth");                              # UFO direct
# fSim.venue_go("st_petersburg");                              # UFO direct
# fSim.venue_go("monument_valley");                              # UFO direct
# fSim.venue_go("cannes");                              # UFO direct
# fSim.venue_go("san_francisco");                              # UFO direct
# fSim.venue_go("istanbul");                              # UFO direct
# fSim.venue_go("kazan", { mode: "reposition" });         # for a JSBSim or YASim aircraft
# fSim.fly_race("Budapest", { laps: 2 });

=======================================

# fSim.venue_go("london");                              # UFO direct
# fSim.venue_go("barcelona");                              # UFO direct
# fSim.venue_go("abu_dhabi");                              # UFO direct
# fSim.venue_go("new_york");                              # UFO direct
fSim.venue_go("rovinj");                              # UFO direct
fSim.venue_go("rio");                              # UFO direct
props.dump(props.globals.getNode("/sim/terrasync"));

geo.put_model("Aircraft/ufo/Models/cursor.ac", 47.49889, 19.04361, 126.0);


=======================================
fSim.water_scan(47.4995, 47.5140, 16, 19.0360, 19.0520, 5, 1.0);
# fSim.survey();
# fSim.water_scan(47.4930, 47.4995, 8, 19.0400, 19.0540, 5, 1.0);


var v = {
    lat: 43.54699999999999,
    lon: 7.027999999999999,
};
var gi = geodinfo(v.lat, v.lon);
print (sprintf("lat %.6f lon %.6f  scenery %.1f ft ", v.lat, v.lon, (gi == nil) ? 0 : gi[0] * 3.28084));
=======================================
fSim.survey("london");
fSim.venue_go("barcelona");                              # UFO direct
fSim.fly_race("Barcelona", { laps: 2 });
fSim.venue_go("interlaken");                              # UFO direct
fSim.fly_race("Interlaken", { laps: 2 });
fSim.venue_go("cannes");                              # UFO direct
fSim.fly_race("Cannes", { laps: 2 });
# fSim.venue_go("san_francisco");                              # UFO direct
# fSim.fly_race("San Francisco", { laps: 2 });
# fSim.venue_go("monument_valley");                              # UFO direct
# fSim.fly_race("Monument Valley", { laps: 2 });
# fSim.venue_go("london");                              # UFO direct
# fSim.fly_race("London", { laps: 2 });

=======================================
# list every model FlightGear has placed
foreach (var m; props.globals.getNode("/models").getChildren("model")) print(m.getIndex(), " ", m.getValue("path"), " ", m.getValue("latitude-deg"), " ", m.getValue("longitude-deg"));
setprop("position/latitude-deg", 36.99655971153327);
setprop("position/longitude-deg", -110.0920157823899);

# Rather than upload a cloned model for the ghost the memory efficient approach is to use the same model with a texture switch in the two animations at the end of the model config file (attached)
# Note I have removed most of the functionality of the model which is intended as a main aircraft
# What is your view?

--terrasync-dir=TerraSync2
=======================================
# What a geodinfo call costs on your machine.
var t = systime(); for (var i = 0; i < 1000; i += 1) geodinfo(59.9 + i * 1e-4, 10.7); print((systime() - t), " ms per call");
=======================================

var get_geo = func(){
    var forward_m = 12000.0;
    var my_lat = getprop("spitfireXVI/position/latitude-deg");
    var my_lon = getprop("spitfireXVI/position/longitude-deg"); # Fallback longitude
    var heading = getprop("spitfireXVI/orientation/true-heading-deg"); # Fallback longitude
    my_lat += forward_m * math.cos(heading * D2R) / fSim.m_per_deg_lat;
    my_lon += forward_m * math.sin(heading * D2R) / fSim.m_per_deg_lon;
    var gi = geodinfo(my_lat, my_lon);
    print(my_lat, my_lon, (gi == nil) ? "nil" : gi[0] * 3.28084);
    settimer(get_geo, 1.0);
    return
}
get_geo();

=======================================
# fgelev
# FG installed at AppImage only unpacked when run
echo "wp1 7.0280 43.5570" | \
  FG_ROOT=/home/michael-wilkinson/.fgfs/fgdata_2024_1 \
  FG_SCENERY=/home/michael-wilkinson/.fgfs/TerraSync \
  /tmp/.mount_flighthfbgnL/usr/bin/fgelev

  echo "wp1 -110.1000 36.9830" | /tmp/.mount_flighthfbgnL/usr/bin/fgelev --fg-root=/home/michael-wilkinson/.fgfs/fgdata_2024_1 --fg-scenery=/home/michael-wilkinson/.fgfs/TerraSync



=======================================
  ./tools/fetch_venues.sh --gpx Courses/oslo-mosquito-raid-1942-09-25.gpx ~/.fgfs/TerraSync

# Put oslo-mosquito-raid-1942-09-25.gpx in Courses/.
# Fetch the scenery along the route: ./tools/fetch_venues.sh --gpx Courses/oslo-mosquito-raid-1942-09-25.gpx ~/.fgfs/TerraSync. That's 44 one-degree squares; the North Sea ones have little in them.
# Fly it with fSim.venue_go("oslo_raid", { fly: {} });. A plain fSim.fly_course(...) typed straight after venue_go now waits for the scenery, as fly_race does.
# The --gpx path is read relative to the folder you run the command from, like any other shell path.

fSim.venue_go("oslo_raid", { fly: {} });

=======================================
var name = "okanagan_fire";
fSim.venue_go(name);
# fSim.set_payload(5555.0);
# fSim.set_payload(5055.0);
# fSim.ff_survey(name);


# fSim.ff_drop_test("okanagan_fire", { side: "left" });
# fSim.ff_drop_test("okanagan_fire", { side: "left" , mode: "trail" });
=======================================
# version 0.32.2

fSim.ff_drop_test("okanagan_fire", { side: "left" , mode: "trail", offset_m: 10.0, volume_l: 4000.0, track_deg: 90.0,  });
# aims a drop along a flank, drops it and scores it; 
# opts: side, along, h_ft, kt, mode, volume_l, track_deg, with, offset_m, offset ("best")
=======================================

fSim.ff_drop_run("okanagan_fire", { side: "left", fill: 1 });

fSim.FF_MARKER_MODEL = "./Models/oilrig09_flame2000.xml";
var name = "okanagan_fire";
# fSim.ff_markers(name, "./Models/oilrig09_flame2000.xml");
# fSim.ff_markers(name, "/home/michael-wilkinson/Desktop/Bombable 5.0/Bombable/Nasal/Models/oilrig09_flame2000.xml");
# fSim.ff_markers(name, "/home/michael-wilkinson/Desktop/Bombable 5.0/Bombable/Nasal/Models/oilrig09_flame2000.ac");
# fSim.ff_markers(name, "/home/michael-wilkinson/Desktop/Bombable 5.0/Bombable/Nasal/Models/water-tower-150-red-white.xml");
var name = "okanagan_fire";
fSim.ff_markers(name, "./Models/water-tower-150-red-white.xml");
fSim.venue_go(name);

fSim.ff_drop_run("okanagan_fire", { side: "left", fill: 1 , mode: "trail",});
fSim.fS.state.manoeuvre = nil;

=======================================

var name = "okanagan_fire";
fSim.ff_scoop_run(name);


var name = "okanagan_fire";
# fSim.ff_markers(name, "./Models/water-tower-150-red-white.xml",);
# fSim.ff_markers(name, "./Models/water-tower-150-red-white.xml", {random: 1, width_m: 10.0, spacing_m: 50.0});
fSim.ff_markers(name, "./Models/oilrig09_flame2000.xml", {random: 1, width_m: 10.0, spacing_m: 50.0});
fSim.ff_markers(name, "./Models/oilrig09_flame2000.xml");



=======================================
fSim.water_scan();

fSim.water_scan(lat0 = 49.882545, lat1 = 49.916655, rows = 20, lon0 = -119.529249, lon1 = -119.502866, step_m = 200.0, tol_m = 10.0);

    <wpt lat="49.914827" lon="-119.529249">

    <wpt lat="49.916655" lon="-119.505204">

    <wpt lat="49.885762" lon="-119.502866">

    <wpt lat="49.882545" lon="-119.520142">



# fSim.water_scan(lat0, lat1, rows, lon0, lon1, step_m, tol_m) reads FlightGear's scenery in rows across a river, lake or shore and 
# prints, for each row, the water's level (the lowest ground found), 
# each span within tol_m of it with its width and middle, and the material mid-river.
# shows where the scenery has water. The bridge is in the file as an obstacle 25 m above the water, with approximate ends
# prints the lane and its distances. 
# fSim.wa_info("kelowna_water");
# Then use 
# fSim.takeoff({ water: "kelowna_water" });
# or 
# fSim.landing({ water: "kelowna_water" });

=======================================
# fSim.wa_check("kelowna_water");
# fSim.wa_info("kelowna_water");
# fSim.takeoff({ water: "kelowna_water" });
# fSim.landing({ water: "kelowna_water" });
fSim.test_water_landing({ xt_m: 400, hdg_off_deg: 20 });


=======================================
# For rough water from real waves, raise the wind along the lane until fSim.wa_info("kelowna_water") shows waves of 0.5 m. 
# On your lake that takes about 45 kt from 195: the lane's waves scale with the wind, and 
# you saw 0.22 m in 20 kt

# fSim.venue_go("kelowna_water");
# fSim.wa_info("kelowna_water");
# fSim.test_water_landing({ technique: "rough" })


# fSim.switch_aircraft("/seafireIII");
# fSim.switch_aircraft("/ju87");
# fSim.switch_aircraft("/F15");
# fSim.switch_aircraft("/spitfireXVI");
# fSim.switch_aircraft("/fkdr1");
# fSim.switch_aircraft("/edge540");
# fSim.switch_aircraft("/mosquitoFBVI");
# fSim.switch_aircraft("/CL415");
# fSim.switch_aircraft("/F35C");

=======================================
var p = geo.aircraft_position();
p.apply_course_distance(getprop("/orientation/heading-deg"), 300);
print(p.lat());
print(p.lon());
fgcommand("add-aiobject", props.Node.new({
    "type": "static",
    # "model": "AI/Aircraft/CL415/Bombardier-415/Models/cl415_fSim.xml",
    "model": "/home/michael-wilkinson/Desktop/Bombable 5.0/Bombable/FGData/AI/Aircraft/CL415/Bombardier-415/Models/cl415_fSim.xml",
    "latitude": p.lat(), "longitude": p.lon(),
    "altitude": geo.elevation(p.lat(), p.lon()) * M2FT + 30,
    "search-order": "DATA_ONLY" }));

fgcommand("load-scenario", props.Node.new({ "name": "fsim_test" }));

fSim.aircraft_add({ livery: "newfoundland.png" });
=======================================


# var name = "okanagan_fire";
# fSim.ff_mission_stop(name);
# fSim.ff_mission(name, { loads: 3 });

fSim.aircraft_add({ livery: "newfoundland.png" });

=======================================
# fSim.venue_go("okanagan_fire");
# fSim.ff_mission("okanagan_fire", { loads: 3, aircraft: 2 });
# fSim.ff_markers("okanagan_fire", "");
# fSim.view_aircraft(1);
# fSim.view_aircraft(2);
# fSim.view_aircraft(3);
=======================================

fSim.circle_test();             # 45 deg bank, right turn
# fSim.circle_test(30, "left");
# fSim.circle_test_ufo();       # put the UFO at the circle's centre again
# fSim.circle_test(0);          # end: wings level

=======================================
# fSim.anim_smooth(0);   # the old way, moved by the sim clock: the stop-start should come back
# fSim.anim_smooth(1);   # the display clock, the default

=======================================
BASH
zgrep -E "^(1 |16 |17 |101 )" /home/michael-wilkinson/.fgfs/fgdata_2024_1/Airports/apt.dat.gz | \
awk '/^(1|16|17) / { code=$5; type=$1; $1=$2=$3=$4=$5=""; name=$0 } /^101 / { if (!seen[code]++) print code "\t" name }'


# Once you confirm the .surface string/value your build uses (such as "water" or integer 13 in X-Plane surface codes, depending on version), 
# check rwy.surface directly inside your loop:
var nearby = findAirportsWithinRange(100); # nautical miles
foreach (var apt; nearby) {
    foreach (var rwy_id; keys(apt.runways)) {
        var rwy = apt.runways[rwy_id];
        if (rwy.surface != nil and (typeof(rwy.surface) == "scalar" or find("water", string(rwy.surface)) >= 0)) {
            print(apt.id ~ " (" ~ apt.name ~ ") - " ~ rwy_id ~ " surface: " ~ rwy.surface);
        }
    }
}

# Run this in the Nasal Console on a known seaplane base (such as PALH or 0FD6) 
# to inspect its runways and surface values directly:
var apt = airportinfo("PALH");
print("Airport: ", apt.id, " - ", apt.name);
foreach (var rwy_id; keys(apt.runways)) {
    var rwy = apt.runways[rwy_id];
    print(rwy_id, " -> surface=", rwy.surface, " | len=", rwy.length, " | hdg=", rwy.heading);
}

runway and taxiway records use numeric surface type codes
1 Asphalt
2 Concrete
3 Turf or grass
4 Dirt
12 Dry lakebed
13 Water runways
14 Snow or ice
15 Transparent
=======================================

# fSim.venue_go("tobermory_fire");
# fSim.ff_mission("tobermory_fire", { loads: 3, aircraft: 2 });

# fSim.view_aircraft(1);
# fSim.view_aircraft(2);
# fSim.view_aircraft(3);

var name = "tobermory_fire";
# fSim.ff_markers(name, "./Models/water-tower-150-red-white.xml",);
# fSim.ff_markers(name, "./Models/water-tower-150-red-white.xml", {random: 1, width_m: 10.0, spacing_m: 50.0});
fSim.ff_markers(name, "./Models/oilrig09_flame2000.xml", {random: 1, width_m: 10.0, spacing_m: 150.0});

=======================================
fSim.landing({ icao: "LFML", runway: "31R" });
fSim.test_landing({ icao: "LFML", runway: "31R" });
fSim.takeoff({ icao: "LFML", runway: "31R", alt_ft: 3000 });
# fSim.takeoff({ place: 0 });
=======================================

python3 fsim_scenarios.py path/to/fSim.nas path/to/Bombable/Scenarios 3
python3 fsim_relpaths.py .../seafireIII/Models/spitfire_model.xml /seafireIII --dry

cd "/home/michael-wilkinson/Desktop/Bombable 5.0/Bombable/Nasal/Helpers/tools"
python3 fsim_relpaths.py "/home/michael-wilkinson/Desktop/Bombable 5.0/Bombable/FGData/AI/Aircraft/Ju87/Models/ju87.xml" /ju87 --dry

=======================================

# Height: from what the water already has, which on a lake comes from its fetch and the wind. 
# You can set any height with 
fSim.set_waves(hs_m, tp_s, from_deg);
fSim.set_waves(0.8, 5.0);
# To return each water to its own.
# fSim.set_waves();
var name = "tobermory_fire";
fSim.ff_scoop_run(name, { technique: "rough" , water: 0 });


# fSim.landing({ water: "tobermory_fire" });
# fSim.takeoff({ water: "tobermory_fire" });
# fSim.test_water_landing({ xt_m: 400, hdg_off_deg: 20 });

=======================================
BASH
# to parse log file for fSim messages, use this command in a terminal:
awk 'match($0, /\[INFO\]:nasal[[:space:]]+\/builds\/flightgear\/fgmeta\/flightgear\/src\/Scripting\/NasalSys\.cxx:568:[[:space:]]*/) { print substr($0, RSTART + RLENGTH) }' /home/michael-wilkinson/.fgfs/fgfs.log > /home/michael-wilkinson/.fgfs/fgfs_fSim.log
=======================================


# fSim.landing({ carrier: "clemenceau" });     # the scenario carrier
# fSim.takeoff({ carrier: 1 });                          # free run, 120 m from the bow
# fSim.takeoff({ carrier: 1, spot_m: 150, flaps: 0.3 });
# fSim.takeoff({ carrier: 1, catapult: 1 });
fSim.test_curved_carrier_landing({ ship_kt: 20, ship_hdg: 0 });
fSim.test_curved_carrier_landing({ carrier: "illustrious" });     # the scenario carrier



# fSim.landing({ carrier: "nimitz" });     # the scenario carrier
# fSim.test_landing({ carrier: "nimitz" });     # the scenario carrier
# fSim.takeoff({ carrier: 1, catapult: 1 });
# fSim.landing({ carrier: "nimitz", pattern: "overhead" });

=======================================
cd ~/Downloads && unzip -o fSim_harness.zip
cd fSim_harness
./run_all.sh "/home/michael-wilkinson/Desktop/Bombable 5.0/Bombable/Nasal/fSim.nas" --quiet

=======================================

fSim.airwake(1, 1.5);

=======================================

var nearby = findAirportsWithinRange(100); # nautical miles
foreach (var apt; nearby) {
    foreach (var rwy_id; keys(apt.runways)) {
        var rwy = apt.runways[rwy_id];
        if (rwy.surface != nil and (typeof(rwy.surface) == "scalar" and rwy.surface == 13)) {
            print(apt.id ~ " (" ~ apt.name ~ ") - " ~ rwy_id ~ " surface: " ~ rwy.surface);
        }
    }
}


=======================================
zgrep -E "^(1 |16 |17 |101 )" /home/michael-wilkinson/.fgfs/fgdata_2024_1/Airports/apt.dat.gz | \
awk '/^(1|16|17) / { code=$5; type=$1; $1=$2=$3=$4=$5=""; name=$0 } /^101 / { if (!seen[code]++) print code "\t" name }'


zgrep -E "^(1 |16 |17 )[^ ]* *(PALH|0FD6)\b" /home/michael-wilkinson/.fgfs/fgdata_2024_1/Airports/apt.dat.gz
zgrep -c "^16 " /home/michael-wilkinson/.fgfs/fgdata_2024_1/Airports/apt.dat.gz
zgrep -c "^101 " /home/michael-wilkinson/.fgfs/fgdata_2024_1/Airports/apt.dat.gz


=======================================

# create a list of Canadian seaplane bases
APT_DAT=/home/michael-wilkinson/.fgfs/fgdata_2024_1/Airports/apt.dat.gz
zgrep -E "^(16|101|1302) " "$APT_DAT" | awk '
function flush_record() {
    if (in_seaplane && (code ~ /^C/ || country ~ /Canada/)) {
        printf "%-8s | %-6s ft | %s\n", code, elev, name
    }
}
/^16 / {
    flush_record()
    in_seaplane = 1
    elev = $2
    code = $5
    country = ""
    $1 = $2 = $3 = $4 = $5 = ""
    sub(/^[[:space:]]+/, "", $0)
    name = $0
    next
}
/^1302 country / {
    if (in_seaplane) {
        $1 = $2 = ""
        sub(/^[[:space:]]+/, "", $0)
        country = $0
    }
    next
}
/^101 / {
    next
}
END {
    flush_record()
}
' | sort -k1,1

=======================================

# print out lon lat waterlane co-ords for a few Canadian seaplane bases
var sample = ["CYHC", "CYWH", "CAA9", "CAML", "CZSW", "C39"];
foreach (var code; sample) {
    var apt = airportinfo(code);
    if (apt == nil) {
        print(code, " -> airportinfo() returned nil");
    } else {
        var rwys = keys(apt.runways);
        print(code, " (", apt.name, ") runways=", size(rwys));
        foreach (var k; rwys) {
            var r = apt.runways[k];
            if (r.surface == 13 and r.lat != nil and r.lon != nil and r.length != nil and r.heading != nil) {
                var alt_m = (apt.elevation != nil) ? (apt.elevation * 0.3048) : 0.0;

                var start = geo.Coord.new();
                start.set_latlon(r.lat, r.lon, alt_m);

                var end = geo.Coord.new();
                end.set_latlon(r.lat, r.lon, alt_m);
                end.apply_course_distance(r.heading, r.length);

                var s_ll = start.latlon();
                var e_ll = end.latlon();
                print(sprintf("  %s surface=%d len=%d hdg=%d | start=(%.6f, %.6f) end=(%.6f, %.6f)",
                              k, int(r.surface), int(r.length), int(r.heading),
                              s_ll[1], s_ll[0], e_ll[1], e_ll[0]));
            }
        }
    }
}

=======================================
# search centred on Vanvouver
var vancouver = geo.Coord.new();
vancouver.set_latlon(54, -130, 220.0); # ~CZSW, Seal Cove (verify exact coords if needed)

var range_nm = 500;
var nearby = findAirportsWithinRange(vancouver, range_nm);
if (nearby == nil or size(nearby) == 0) {
    nearby = findAirportsWithinRange(range_nm);
}

var matches = 0;
foreach (var apt; nearby) {
    if (apt == nil or apt.runways == nil) {
        continue;
    }

    var name_lc = string.lc(apt.name ~ "");
    var name_flag = (find("seaplane", name_lc) >= 0
                  or find("water", name_lc) >= 0
                  or find("float", name_lc) >= 0
                  or find("[s]", name_lc) >= 0);

    var water_lanes = [];
    foreach (var rwy_id; keys(apt.runways)) {
        var rwy = apt.runways[rwy_id];
        if (rwy != nil and rwy.surface == 13) {
            append(water_lanes, rwy_id);
        }
    }

    if (size(water_lanes) > 0 or name_flag) {
        var elev_ft = (apt.elevation != nil) ? int(apt.elevation) : -1;
        print(sprintf("%s | %d ft | %s | lanes(13)=[%s]",
                      apt.id, elev_ft, apt.name, string.join(",", water_lanes)));
        matches += 1;
    }
}

print(sprintf("Seaplane/water matches: %d (target > 3)", matches));
=======================================

# search centred on Vanvouver
var vancouver = geo.Coord.new();
vancouver.set_latlon(54, -130, 220.0); # ~CZSW, Seal Cove (verify exact coords if needed)

var range_nm = 500;
var nearby = findAirportsWithinRange(vancouver, range_nm, "seaplane");

foreach (var apt; nearby) {
    if (apt == nil or apt.runways == nil) {
        continue;
    }

    var name_lc = string.lc(apt.name ~ "");
    var name_flag = (find("seaplane", name_lc) >= 0
                  or find("water", name_lc) >= 0
                  or find("float", name_lc) >= 0
                  or find("[s]", name_lc) >= 0);

    var water_lanes = [];
    foreach (var rwy_id; keys(apt.runways)) {
        var rwy = apt.runways[rwy_id];
        if (rwy != nil and rwy.surface == 13) {
            append(water_lanes, rwy_id);
        }
    }

    if (size(water_lanes) > 0 or name_flag) {
        var elev_ft = (apt.elevation != nil) ? int(apt.elevation) : -1;
        print(sprintf("%s | %d ft | %s | lanes(13)=[%s]",
                      apt.id, elev_ft, apt.name, string.join(",", water_lanes)));
        matches += 1;
    }
}
=======================================

fSim.takeoff({ icao: "CYHC", runway: "07W", alt_ft: 1000 });
fSim.takeoff({ icao: "CYHC", alt_ft: 1000 });
# fSim.takeoff({ icao: "LFML", runway: "31R", preview: 1 });   # print the phase 0 check only
# fSim.takeoff({ icao: "LFML", runway: "13R", flaps: 0 });     # shorter runway, no flap

=======================================

# var a = airportinfo("CYHC"); foreach (var k; keys(a.runways)) print(k, " ", a.runways[k].surface, " ", a.runways[k].heading);
# fSim.takeoff({ icao: "CYHC", alt_ft: 1000 });


fSim.landing({ icao: "CYHC"});

=======================================

var tower_distance = func(icao) 
{

    var a = airportinfo(icao); var t = a.tower(); 
    fSim.update_m_per_deg_at(a.lat);
    var x = (t.lat - a.lat) * fSim.m_per_deg_lat;
    var y = (t.lon - a.lon) * fSim.m_per_deg_lon;
    return math.sqrt(x * x + y * y);
}
print(sprintf("EGOD tower distance (m): %.1f", tower_distance("EGOD")));
print(sprintf("LFML tower distance (m): %.1f", tower_distance("LFML")));
print(sprintf("LFMN tower distance (m): %.1f", tower_distance("LFMN")));
print(sprintf("CZSW tower distance (m): %.1f", tower_distance("CZSW")));
print(sprintf("CYHC tower distance (m): %.1f", tower_distance("CYHC")));
print(sprintf("KSFO tower distance (m): %.1f", tower_distance("KSFO")));

var a = airportinfo("LFML"); var t = a.tower(); print(t.lat, " ", t.lon, "  ref ", a.lat, " ", a.lon, sprintf(" diff %.4f and %.4f", t.lat - a.lat, t.lon - a.lon));
var a = airportinfo("CZSW"); var t = a.tower(); print(t.lat, " ", t.lon, "  ref ", a.lat, " ", a.lon, sprintf(" diff %.4f and %.4f", t.lat - a.lat, t.lon - a.lon));
var a = airportinfo("LFMN"); var t = a.tower(); print(t.lat, " ", t.lon, "  ref ", a.lat, " ", a.lon, sprintf(" diff %.4f and %.4f", t.lat - a.lat, t.lon - a.lon));
var a = airportinfo("EGOD"); var t = a.tower(); print(t.lat, " ", t.lon, "  ref ", a.lat, " ", a.lon, sprintf(" diff %.4f and %.4f", t.lat - a.lat, t.lon - a.lon));
var a = airportinfo("CYHC"); var t = a.tower(); print(t.lat, " ", t.lon, "  ref ", a.lat, " ", a.lon, sprintf(" diff %.4f and %.4f", t.lat - a.lat, t.lon - a.lon));

var range_nm = 100;
var nearby = findAirportsWithinRange(vancouver, range_nm, "seaplane");

foreach (var apt; nearby) {
    if (apt == nil or apt.runways == nil) {
        continue;
    }

    var name_lc = string.lc(apt.name ~ "");
    var name_flag = (find("seaplane", name_lc) >= 0
                  or find("water", name_lc) >= 0
                  or find("float", name_lc) >= 0
                  or find("[s]", name_lc) >= 0);

    var water_lanes = [];
    foreach (var rwy_id; keys(apt.runways)) {
        var rwy = apt.runways[rwy_id];
        if (rwy != nil and rwy.surface == 13) {
            append(water_lanes, rwy_id);
        }
    }

    if (size(water_lanes) > 0 or name_flag) {
        var elev_ft = (apt.elevation != nil) ? int(apt.elevation) : -1;
        print(sprintf("%s | %d ft | %s | lanes(13)=[%s]",
                      apt.id, elev_ft, apt.name, string.join(",", water_lanes)));
        matches += 1;
    }
}


var fSim.TAXI_TOWER_M     = 100.0;    # m    the start in front of the tower, towards the runway

# fSim.takeoff({ icao: "CYHC", alt_ft: 1000 });
# fSim.test_landing({ icao: "LFML"});
# fSim.takeoff({ icao: "LFML", runway: "31R", alt_ft: 1000, taxi:1, land: 1 });
# fSim.takeoff({ icao: "EGOD", runway: "13", alt_ft: 1000, taxi:1 });
# fSim.test_landing({ icao: "EGOD", taxi: 1});
# fSim.takeoff({ icao: "LFMN", runway: "13", alt_ft: 1000, taxi:1 });
# fSim.landing({ icao: "LFMN"});
# fSim.landing({ icao: "CYHC"});
# fSim.landing({ icao: "CZSW"});




=======================================
# to parse log file for fSim messages, use this command in a terminal:
awk 'match($0, /\[INFO\]:nasal[[:space:]]+\/builds\/flightgear\/fgmeta\/flightgear\/src\/Scripting\/NasalSys\.cxx:568:[[:space:]]*/) { print substr($0, RSTART + RLENGTH) }' /home/michael-wilkinson/.fgfs/fgfs.log > /home/michael-wilkinson/.fgfs/fgfs_fSim.log


#fSim.TAXI_TOWER_M     = 100.0;    # m    the start in front of the tower, towards the runway

 fSim.takeoff({ icao: "CYHC", alt_ft: 1000 });
 #fSim.test_landing({ icao: "CYHC", land: 1});
#fSim.takeoff({ icao: "LFTH", runway: "05", alt_ft: 1000, taxi:1, land: 1 });
#fSim.takeoff({ icao: "EGOD", runway: "35", alt_ft: 1000, taxi:1 });
# fSim.test_landing({ icao: "EGOD", taxi: 1});
 #fSim.takeoff({ icao: "LFMN", runway: "04L", alt_ft: 1000, taxi:1 });
# fSim.landing({ icao: "LFMN"});
# fSim.landing({ icao: "CYHC"});
# fSim.landing({ icao: "CZSW"});
fSim.takeoff({ icao: "CYHC", runway: "25W", alt_ft: 1000, taxi: 1 });
fSim.takeoff({ icao: "CYWH", runway: "25W", alt_ft: 1000, taxi: 1 });
 fSim.test_landing({ icao: "CYWH", water: 1});
#  fSim.landing({ icao: "LFMN"});
#  fSim.takeoff({ icao: "LFMN", runway: "22R", alt_ft: 1000, taxi:1 });
#  fSim.landing({ icao: "LFMU"});
#  fSim.takeoff({ icao: "LFMU", runway: "28", alt_ft: 1000, taxi:1 });
#  fSim.landing({ icao: "LFMT", runway: "31L"});
#  fSim.takeoff({ icao: "LFMT", runway: "31L", alt_ft: 1000, taxi:0 });


=======================================
# Use a short Blender Python snippet that reads bpy.context.selected_objects and writes the names to your clipboard (or a text/XML file) 
# so you can paste them straight into your FlightGear animation XML
bpy.context.window_manager.clipboard = "\n".join(obj.name for obj in bpy.context.selected_objects)



fSim.takeoff({ icao: "LFML", runway: "31R", alt_ft: 3000 });
fSim.takeoff({ place: 0 });                       # again, from where a landing stopped
fSim.takeoff({ icao: "LFML", runway: "31R", preview: 0, flaps: 0.8, speed_kt: 270, alt_ft: 3000, hdg: 220 });




var opts = {
    icao: "LFML", 
    runway:"13R", 
    dist_m: 7000.0, 
    agl_ft: 1500, 
    xt_m: 100.0, 
    hdg_off_deg: 5.0, 
    speed_kt: 200.0,
};
var which = [1,2,4,5,6];
# opts={};

# fSim.test_landing(opts);
fSim.test_landing_aborts(which, opts);
# RESULT:  Many of the tests 1-5 fail
=======================================
# accelerates on a runway at full throttle to v_stop, then brakes to a stop, 
# and compares time and distance with an independent integration. 
# opts: icao, runway, flaps 0.5, v_stop Vr.
var opts = {
    icao: "LFML", 
    runway:"13R", 
    flaps: 0.5, 
    v_stop: 40, 
};

fSim.test_accel_stop(opts);
=======================================

fSim.fS.state.monitor = nil;
var opts = {
    icao:"EGOD",  # nearest airport
    runway:"17",  # end best aligned with hdg or the present heading
    place: 1,  # 1
    flaps:0,  # 0 1  0.5
    alt_ft: 3300,  # ft MSL runway + 1500
    hdg: 350,  # deg runway heading
    speed_kt:  ,  #kt cruise_speed_mps, else 0.6 x max speed
    schedule: "max_rate" ,  #"max_angle"
    force:  0,  #
    preview:  0,  #
    monitor_rows: 500,  #
};
fSim.takeoff( opts );
# fSim.fS.state.monitor = 1;
# fSim.monitorValues(0, 10, 1);

# RESULTS:  accelerating to raise flaps when no flaps are set
# could give time reached target altitude


=======================================

# fSim.series_cases(key, values, base_opts, base_start, where) 
# builds a one-parameter sweep of an option, or of a start value with where = "start". 
fSim.run_series("takeoff", fSim.series_cases("flaps", [0, 0.5, 1.0]));
fSim.run_series("landing", fSim.series_cases("aim_m", [500, 200]));
fSim.run_series("landing", fSim.series_cases("aim_m", [500, 200],  {glide_deg: 5.0}, {speed_kt: 140, alt_ft: 1333}));
fSim.run_series("landing", fSim.series_cases("aim_m", [500, 200],  {icao: "LFML", glide_deg: 3.0}, {speed_kt: 120, alt_ft: 1333}), {max_s: 500});

=======================================
# rotation axes for control surfaces - blender python

import bpy
import bmesh
from mathutils import Vector

obj = bpy.context.edit_object
if obj is None or obj.type != 'MESH':
    raise RuntimeError("Select a mesh object in Edit Mode.")

bm = bmesh.from_edit_mesh(obj.data)
verts = [v for v in bm.verts if v.select]

if len(verts) != 2:
    raise RuntimeError(f"Expected exactly 2 selected vertices, got {len(verts)}.")

mw = obj.matrix_world
pts = [mw @ v.co for v in verts]
mapped = [Vector((p.x, p.y, p.z)) for p in pts]

(x1, y1, z1), (x2, y2, z2) = mapped

text = "\n".join([
    f"\t\t\t<x1-m>{x1:.3f}</x1-m>",
    f"\t\t\t<y1-m>{y1:.3f}</y1-m>",
    f"\t\t\t<z1-m>{z1:.3f}</z1-m>",
    f"\t\t\t<x2-m>{x2:.3f}</x2-m>",
    f"\t\t\t<y2-m>{y2:.3f}</y2-m>",
    f"\t\t\t<z2-m>{z2:.3f}</z2-m>",
])

bpy.context.window_manager.clipboard = text
print(text)

=======================================
# the dive log provides alt, speed, elapsed time for ecah phase
# 
fSim.run_series("dive", fSim.series_cases("clearance_ft", [50, 300, 1000], { pullout_agl_ft: 2000 , preview: 1,}));
fSim.run_series("dive", fSim.series_cases("alt_ft", [6000, 6500, 7500], { pullout_agl_ft: 2000, preview: 0} , {}, "start"));
fSim.run_series("dive", fSim.series_cases("speed_kt", [180, 200, 240], { pullout_agl_ft: 2000, preview: 0} , {}, "start"));

fSim.fS.state.manoeuvre = nil;
fSim.run_series("dive", fSim.series_cases("alt_ft", [7000], { pullout_agl_ft: 2000, preview: 0} , {}, "start"));
fSim.fS.state.monitor = 1;
fSim.monitorValues(0, 200, 0.5);

=======================================

# Option	Unit	Default	Meaning
# ref	–	required	Reference: a hash { lat, lon, alt_ft, hdg, spd_kt }, moved by dead reckoning if spd_kt > 0, or an AI property path such as "/ai/models/carrier[0]".
# course_deg	deg	bearing to the reference	Direction of flight along the line.
# course_rel	–	0	1 = course_deg is measured from the reference's heading: 0 = same direction, from astern; 180 = head-on.
# glide_deg	deg	0	Glide angle; positive descends towards the reference.
# gate_m	m	0	Distance before the reference where the line-up ends.
# gate_dh_ft or gate_alt_ft	ft	glide path height, or present height for a level line	Gate height above the reference, or MSL.
# speed_mps / speed_kt	m/s, kt	cruise_speed_mps, else the speed flown	Line-up speed, never below 1.25 × Vs.
# flaps	0–1	unchanged	Flap fraction commanded at the start; the flaps stay up above VFE.
# then, then_opts	–	none	Manoeuvre started at the gate, and its options.
# on_abort	–	"goaround"	See above.
# ga_margin_ft	ft	goaround_margin_ft, else 1000	Go-around climb above the abort height.
# gate_xt_m, gate_dh_tol_ft, gate_hdg_deg	m, ft, deg	see Gate	Override the gate tolerances.
# force, preview, monitor_rows	–	–	As in section 1.

# straight in to a fixed point, level, gate 2 km before it
fSim.start_manoeuvre(fSim.modelName, fSim.fS.state, "lineup",
    { ref: { lat: 43.316, lon: 5.135, alt_ft: 74, hdg: 200, spd_kt: 0 }, course_deg: 200, gate_m: 2000, gate_dh_ft: 2000 });

# from astern of a moving AI object, 3 degree glide, reposition allowed
fSim.start_manoeuvre(fSim.modelName, fSim.fS.state, "lineup",
    { ref: "/ai/models/carrier[0]", course_rel: 1, course_deg: 0, glide_deg: 3, gate_m: 1500, on_abort: "reposition" });

fSim.takeoff({ icao: "LFML", runway: "13L", alt_ft: 1000 });

fSim.start_manoeuvre(fSim.modelName, fSim.fS.state, "lineup",
    { ref: { lat: 43.2, lon: 5.18, alt_ft: 74, hdg: 170, spd_kt: 10 }, course_deg: 0, gate_m: 2000, gate_dh_ft: 200 });
# ERROR persistence of onscreen messages REFUSED lineup
# airplane heading 166.7 deg; ship heading 170 deg
# a magnetic compass points about 2.8° to 2.85° east (roughly 2° 51′ E) of true north at Marseille
# but the models report true heading so the compass correction is not the cause
# likely the easterly cross wind of 16 fps or 10 knots:  the plane is turned 5 degrees into the wind

# turn-off wind
# attempt to lineup on gate ahead of the ship flying in a counter direction so the gate is ahead of its bow
fSim.start_manoeuvre(fSim.modelName, fSim.fS.state, "lineup",
    { ref: "/ai/models/carrier[0]", course_rel: 0, course_deg: -5, glide_deg: 1.5, gate_alt_ft: 122, gate_m: 500, on_abort: "reposition" });
# automatically deployed flaps
# ERROR:  took heading 355 when ship at 170; course deg -5 used as an absolute bearing because course_rel = 0
# is the funnel size a half-height -width?

fSim.start_manoeuvre(fSim.modelName, fSim.fS.state, "lineup",
    { ref: "/ai/models/carrier[0]", course_rel: 0, course_deg: 0, speed_kt: 175, gate_hdg_deg: 0.1, gate_m: 2000, gate_dh_ft: 200 });
fSim.start_manoeuvre(fSim.modelName, fSim.fS.state, "lineup",
    { ref: "/ai/models/carrier[0]", course_rel: 0, course_deg: 188, glide_deg: 5, gate_m: 2000, gate_dh_ft: 200 });

=======================================

fSim.takeoff({ icao: "LFML", runway: "13R", alt_ft: 500 });

var after_takeoff = func() {
    if(fSim.fS.state.manoeuvre != nil) 
    {
        settimer (func{after_takeoff();}, 1.0);
    }
    else
    {
        var airport_id = "LFMQ"; 
        var apt = airportinfo(airport_id);
        var init_back_m = 12000.0;
        var init_runway = "12";
        var init_from_airport = 1;
        #CLAUDE- if (apt != nil and size(apt.runways) > 0) {
        if (init_from_airport and apt != nil and size(apt.runways) > 0) {   #CLAUDE~ 0.40.14: init_from_airport
            var runways_list = values(apt.runways);
            var first_rwy = contains(apt.runways, init_runway) ? apt.runways[init_runway] : runways_list[0];
            fSim.update_m_per_deg_at(first_rwy.lat);                              #CLAUDE+ 0.27.3: the scales at the runway, not at FlightGear's main aircraft
            var back_rad = (first_rwy.heading + 180.0) * D2R;
            var init_lat = first_rwy.lat + init_back_m * math.cos(back_rad) / fSim.m_per_deg_lat;
            var init_lon = first_rwy.lon + init_back_m * math.sin(back_rad) / fSim.m_per_deg_lon;
            var init_hdg = first_rwy.heading;    

            var apt_elev_ft = apt.elevation * 3.28084 or 0.0;
            init_alt_ft = apt_elev_ft;
            print("fSim.nas: Lineup to " ~ airport_id ~ " Landing gate at Lat: " ~ init_lat ~ ", Lon: " ~ init_lon ~ ", Alt: " ~ init_alt_ft ~ ", rwyId: " ~ first_rwy.id ~ ", init_hdg " ~ init_hdg);
            fSim.start_manoeuvre(fSim.modelName, fSim.fS.state, "lineup",
                { ref: { lat: init_lat, lon: init_lon, alt_ft: apt_elev_ft }, 
                # course_deg: init_hdg,
                course_rel: 0, 
                gate_m: 1000, 
                speed_kt: 170,                 
                gate_dh_ft: 1500,
                glide_deg: 3,
                then: "landing",
                then_opts: {icao: airport_id, runway: first_rwy.id }, 
                on_abort: "reposition",
                });
        }
    }
}

after_takeoff();
=======================================
var after_course = func() {
    if(fSim.fS.state.manoeuvre != nil) 
    {
        settimer (func{after_course();}, 1.0);
    }
    else
    {
        fSim.landing({ icao: "LFMQ", runway: "13" });
    }
}

var after_takeoff = func() {
    if(fSim.fS.state.manoeuvre != nil) 
    {
        settimer (func{after_takeoff();}, 1.0);
    }
    else
    {
        fSim.fly_course("LFML_LFMQ", { tf: { } });
        after_course();
    }
}

fSim.course_load("courses/LFML_LFMQ.gpx", { alt_ft: 1000, speed_kt: 170 });
fSim.takeoff({ icao: "LFML", runway: "13R", alt_ft: 500 });
after_takeoff();
=======================================
var after_takeoff = func() {
    if(fSim.fS.state.manoeuvre != nil) 
    {
        settimer (func{after_takeoff();}, 1.0);
    }
    else
    {
        fSim.landing({ carrier: "clemenceau" });     # the scenario carrier;
    }
}
fSim.takeoff({ icao: "LFMN", runway: "22R", alt_ft: 500 });
after_takeoff();

=======================================


var after_takeoff = func() {
    if(fSim.fS.state.manoeuvre != nil) 
    {
        settimer (func{after_takeoff();}, 1.0);
    }
    else
    {
        fSim.landing({ carrier: "illustrious" });     # the scenario carrier;
    }
}
fSim.takeoff({ icao: "LMML", runway: "14", alt_ft: 500 });
after_takeoff();
fSim.takeoff({ carrier: "illustrious", catapult: 0, alt_ft: 500 });
# error:  the sea height at carrier position off Malta is -23ft!

fSim.start_manoeuvre(fSim.modelName, fSim.fS.state, "curve", {});
# error - curve should be an option for fSim.landing
# check how the modern F-35 is called 

# error:  NIMITZ_TO_MEASURE is redundant now all parameters have been measured
# error: CARRIERS = {} initially declared nil then assigned
# CARRIERS[carrierName] = carrier_profile;
# should just use carrier_profile?

=======================================
fSim.landing({ carrier: "illustrious", pattern: "curve" });

fSim.takeoff({ carrier: "nimitz", catapult: 1, alt_ft: 2000 });
# error cannot switch carrier profile at runtime

# error aircraft switch fails if attemptto switch shortly after fSim starts in cruise above LFML
=======================================
# explore scenario load / unload
debug.dump(fSim.FSIM_SLOT_LOADED);
print(fSim.fsim_slot_entry("seafireIII"));
print(fSim.FSIM_SCENARIO());
var records = fSim.fsim_scenario_hint();
debug.dump(records);
fgcommand("unload-scenario", props.Node.new({ "name": "carrierIllustrious" }));

var cn = "clemenceau";
fSim.carrierName = cn;
fSim.load_carrier(cn);

var cn = "nimitz";
fSim.carrierName = cn;
fSim.load_carrier(cn);

=======================================
# fSim.switch_aircraft("/seafireIII");
# fSim.switch_aircraft("/ju87");
# fSim.switch_aircraft("/F15");
# fSim.switch_aircraft("/spitfireXVI");
# fSim.switch_aircraft("/fkdr1");
# fSim.switch_aircraft("/edge540");
# fSim.switch_aircraft("/mosquitoFBVI");
# fSim.switch_aircraft("/CL415");
# fSim.switch_aircraft("/F35C");
# fSim.switch_aircraft("/bf109g14");


var cn = "clemenceau";
fSim.carrierName = cn;
fSim.unload_carrier(cn);