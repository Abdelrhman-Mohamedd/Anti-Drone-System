function flightSafety(latest, finished = false) {
  const breach = Boolean(latest?.active_safety_breach ?? latest?.safety_breach);
  const reasons = latest?.active_safety_reasons ?? latest?.safety_reasons ?? [];
  const contact = latest?.contact_surface;
  const guidance = {
    Wall: "Steer away or slide along the wall",
    Roof: "Climb to lift off",
    Underside: "Descend to clear the structure",
  };
  let title = "Within limits";
  let hint = "";
  if (contact && guidance[contact]) {
    title = `${contact} contact`;
    hint = guidance[contact];
  } else if (breach) {
    const reason = reasons[0] || "";
    const obstacle = /^OBSTACLE_CLEARANCE\((.*)\)$/.exec(reason);
    title = obstacle ? `Too close to ${obstacle[1]}`
      : reason ? reason.toLowerCase().replaceAll("_", " ") : "Safety limit exceeded";
    if (obstacle) hint = "Increase clearance";
  } else if (latest?.safety_breach) {
    title = "Clear now";
    hint = "Earlier breach recorded";
  }
  if (finished && breach) hint = "Flight ended at a safety limit";
  const message = hint ? `${title} · ${hint}` : title;
  return { breach, title, hint, message };
}
