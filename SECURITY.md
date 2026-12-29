# Security

Found a security problem? Please email **<support@husarion.com>** with "Security" in the subject, and don't open a public issue.

Tell us:

- which robot and software version you use,
- what an attacker could do,
- how to reproduce it.

We will confirm that we got your report, keep you posted, and agree on a publication date with you. We are happy to credit you.

Fixes go into the latest release, so please check that version first.

## Using the robot safely

ROS 2 does not authenticate or encrypt traffic by default: anyone on the same network can read the robot's topics and send it commands. Keep the robot on a network you trust, and don't expose it directly to the internet.
