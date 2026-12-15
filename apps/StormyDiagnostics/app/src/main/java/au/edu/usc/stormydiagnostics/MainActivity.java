package au.edu.usc.stormydiagnostics;


import android.os.Parcel;
import android.app.Activity;
import android.content.ComponentName;
import android.content.Context;
import android.content.Intent;
import android.content.ServiceConnection;
import android.os.Bundle;
import android.os.IBinder;
import android.os.RemoteException;
import android.view.Gravity;
import android.widget.LinearLayout;
import android.widget.TextView;

public class MainActivity extends Activity {

    private TextView statusText;
    private boolean isBound = false;

    private final ServiceConnection rosConnection = new ServiceConnection() {


        @Override
        public void onServiceConnected(ComponentName name, IBinder service) {
            try {
                String descriptor = service.getInterfaceDescriptor();

                String expectedDescriptor =
                        "com.ubtechinc.cruzr.serverlibutil.aidl.IRemoteService";

                if (!expectedDescriptor.equals(descriptor)) {
                    statusText.setText(
                            "ROS Interface: Unexpected Binder\n\n" +
                                    descriptor + "\n\nNo transaction sent."
                    );
                    return;
                }

                statusText.setText(
                        "ROS Interface: Connected\n\n" +
                                "Binder descriptor:\n" + descriptor +
                                "\n\nRequesting ROS version..."
                );

                requestRosVersion(service, descriptor);

            } catch (RemoteException e) {
                statusText.setText(
                        "ROS Interface: Binder error\n\n" + e.getMessage()
                );
            }
        }


        @Override
        public void onServiceDisconnected(ComponentName name) {
            statusText.setText("ROS Interface: Disconnected");
        }
    };

    @Override
    protected void onCreate(Bundle savedInstanceState) {
        super.onCreate(savedInstanceState);

        LinearLayout layout = new LinearLayout(this);
        layout.setOrientation(LinearLayout.VERTICAL);
        layout.setPadding(32, 32, 32, 32);

        TextView title = new TextView(this);
        title.setText("Stormy Diagnostics");
        title.setTextSize(24);
        title.setGravity(Gravity.CENTER);

        statusText = new TextView(this);
        statusText.setText("ROS Interface: Initialising...");
        statusText.setTextSize(16);
        statusText.setPadding(0, 40, 0, 0);

        layout.addView(title);
        layout.addView(statusText);

        setContentView(layout);

        connectRosService();
    }

    private void connectRosService() {
        Intent intent = new Intent();

        intent.setComponent(new ComponentName(
                "com.ubtechinc.cruzr.coreservices",
                "com.ubtechinc.cruzr.coreservices.ros.RemoteService"
        ));

        intent.setAction(
                "com.ubtechinc.cruzr.coreservices.ros.RemoteService"
        );

        try {
            isBound = bindService(intent, rosConnection, 0);

            if (isBound) {
                statusText.setText("ROS Interface: Waiting for connection...");
            } else {
                statusText.setText("ROS Interface: Binding failed");
            }

        } catch (SecurityException e) {
            statusText.setText(
                    "ROS Interface: Access denied\n\n" + e.getMessage()
            );
        }
    }

    private void requestRosVersion(final IBinder service, final String descriptor) {

        new Thread(new Runnable() {
            @Override
            public void run() {

                Parcel request = Parcel.obtain();
                Parcel response = Parcel.obtain();

                String output;

                try {
                    request.writeInterfaceToken(descriptor);

                    boolean handled = service.transact(
                            46,
                            request,
                            response,
                            0
                    );

                    if (!handled) {
                        output = "ROS Version: Transaction not supported";
                    } else {
                        response.readException();

                        String version = response.readString();

                        output = "ROS Version: " +
                                (version != null ? version : "No version returned");
                    }

                } catch (Exception e) {
                    output = "ROS Version: Error\n\n" + e.toString();

                } finally {
                    request.recycle();
                    response.recycle();
                }

                final String result = output;

                runOnUiThread(new Runnable() {
                    @Override
                    public void run() {
                        if (!isFinishing()) {
                            statusText.setText(
                                    "ROS Interface: Connected\n\n" +
                                            "Binder descriptor:\n" + descriptor +
                                            "\n\n" + result
                            );
                        }
                    }
                });
            }
        }).start();
    }

    @Override
    protected void onDestroy() {
        if (isBound) {
            unbindService(rosConnection);
            isBound = false;
        }

        super.onDestroy();
    }
}
