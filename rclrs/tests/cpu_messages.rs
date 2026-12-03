// Copyright 2026 Open Source Robotics Foundation, Inc.
// SPDX-License-Identifier: Apache-2.0

use std::borrow::Cow;

use ros_env::{sensor_msgs::msg::Image, test_msgs::msg::BoundedSequences};
use rosidl_runtime_rs::{Message, RmwMessage};

#[test]
fn cpu_messages_round_trip_without_requiring_buffer_support() {
    let image = Image {
        data: vec![11, 22, 33],
        ..Default::default()
    };
    let native = Image::into_rmw_message(Cow::Borrowed(&image))
        .into_owned()
        .try_into_cpu()
        .unwrap();
    assert_eq!(Image::try_from_rmw_message(native).unwrap(), image);

    let bounded = BoundedSequences {
        uint8_values: vec![11, 22, 33].try_into().unwrap(),
        ..Default::default()
    };
    let native = BoundedSequences::into_rmw_message(Cow::Borrowed(&bounded))
        .into_owned()
        .try_into_cpu()
        .unwrap();
    assert_eq!(
        BoundedSequences::try_from_rmw_message(native).unwrap(),
        bounded
    );
}

#[test]
fn accelerator_subscriptions_require_runtime_buffer_support() {
    use rclrs::{Context, CreateBasicExecutor, SubscriptionOptions};

    let executor = Context::default().create_basic_executor();
    let node = executor.create_node("buffer_feature_gate_test").unwrap();
    for backends in ["cuda", "any", "cpu,cuda"] {
        let options = SubscriptionOptions::new("image").acceptable_buffer_backends(backends);
        let typed = node.create_subscription::<Image, _>(options.clone(), |_: Image| {});
        let dynamic = node.create_dynamic_subscription(
            "sensor_msgs/msg/Image".try_into().unwrap(),
            options,
            |_, _| {},
        );
        // rclrs rejects the request itself only when the runtime has no buffer support.
        // With support the middleware decides, and it may refuse a backend that is not
        // installed, so the outcome of the creation is not asserted there.
        for result in [typed.map(drop), dynamic.map(drop)] {
            let rejected_by_rclrs = matches!(
                result,
                Err(rclrs::RclrsError::RclError {
                    code: rclrs::RclReturnCode::InvalidArgument,
                    ..
                })
            );
            assert_eq!(
                rejected_by_rclrs,
                !rosidl_runtime_rs::BUFFER_SUPPORT_ENABLED
            );
        }
    }
    node.create_subscription::<Image, _>(
        SubscriptionOptions::new("cpu_image").acceptable_buffer_backends("cpu"),
        |_: Image| {},
    )
    .unwrap();
}
