// The missions. setup: height, along, across in km; propellant in t; wind [m/s, direction in rad]; surprise: wind missing from the forecast, m/s.
export const MISSIONS = [
  { id: "first", name: "First landing", site: "pad", say: "A wide pad on the coast and almost no wind.", setup: { height: 9, along: -0.7, across: 0.1, propellant: 5.6, wind: [2, 1.2], surprise: 0 } },
  { id: "ship", name: "The drone ship", site: "ship", say: "The deck is 52 m wide and there is nothing around it but sea.", setup: { height: 10, along: -1, across: 0.1, propellant: 5.3, wind: [5, 1.2], surprise: 2 } },
  { id: "far", name: "The long way in", site: "ship", say: "You start further out and arrive with speed to the side.", setup: { height: 10, along: -2, across: 0.9, propellant: 5.3, wind: [4, 2.6], surprise: 2 } },
  { id: "gale", name: "Gale warning", site: "ship", say: "Strong wind. Light the engine late: a long burn gives the wind more time to push you away.", setup: { height: 10, along: -1, across: -0.5, propellant: 5.3, wind: [10, 0.4], surprise: 3 } },
  { id: "dry", name: "Nearly empty", site: "ship", say: "The tanks hold only a little more than the landing needs.", setup: { height: 10, along: -1, across: 0.4, propellant: 3, wind: [6, 1.2], surprise: 2 } },
];
